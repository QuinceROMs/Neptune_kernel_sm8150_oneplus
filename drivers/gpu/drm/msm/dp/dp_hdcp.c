// SPDX-License-Identifier: GPL-2.0-only
/*
 * HDCP on DisplayPort with the keys in the secure world. The TAs create and
 * check the messages of the protocol, this driver carries them over AUX. The
 * secure world also turns encryption on when the content asks for it.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device/class.h>
#include <linux/firmware/qcom/qcom_qseecom.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dp_helper.h>
#include <drm/display/drm_hdcp.h>
#include <drm/drm_print.h>

#include "dp_hdcp.h"
#include "dp_reg.h"

#define HDCP_START_DELAY_MS	1000
#define HDCP_RETRY_MS		2000
#define HDCP_POLL_US		(20 * USEC_PER_MSEC)
#define HDCP_POLL_TIMEOUT_US	(2 * USEC_PER_SEC)

/* Commands of the hdcp1 TA */
#define HDCP1_SET_KEY		202

/* Commands of the hdcp2p2 TA */
#define HDCP2_TX_INIT		0x1001
#define HDCP2_TX_DEINIT		0x1002
#define HDCP2_RECEIVED		0x1003
#define HDCP2_SET_HW_KEY	0x1005
#define HDCP2_QUERY_STREAM	0x1006
#define HDCP2_INIT		0x100b
#define HDCP2_DEINIT		0x100c
#define HDCP2_VERIFY_KEY	0x100f
#define HDCP2_SESSION_INIT	0x1010
#define HDCP2_SESSION_DEINIT	0x1011
#define HDCP2_START_AUTH	0x1012

#define HDCP2_CLIENT_VERSION	0x020100
#define HDCP2_DEVICE_DP		0x8002
#define HDCP2_WAIT_RECEIVER_IDS	1

#define HDCP2_MAX_TX_MSG	129
#define HDCP2_MAX_RX_MSG	534

/* DP_HDCP_STATUS */
#define HDCP1_KEYS		GENMASK(18, 16)
#define HDCP1_KEYS_VALID	3
#define HDCP1_AN_READY		GENMASK(9, 8)
#define HDCP1_R0_MATCH		BIT(12)
#define HDCP1_V_MATCH		BIT(13)
#define HDCP1_R0_READY		BIT(14)

/* DP_HDCP_SHA_STATUS */
#define HDCP1_SHA_BLOCK_DONE	BIT(0)
#define HDCP1_SHA_DONE		BIT(4)

#define HDCP1_SW_RESET		BIT(1)
#define HDCP1_MAX_DEVICES	127

struct hdcp2_req {
	__le32 cmd;
	__le32 arg;
};

struct hdcp2_rsp {
	__le32 status;
	__le32 cmd;
	__le32 arg;
};

struct hdcp2_received {
	__le32 cmd;
	__le32 ctx;
	__le32 len;
	u8 msg[HDCP2_MAX_RX_MSG];
} __packed;

/* The words in front of the message depend on the command. */
union hdcp2_msg_rsp {
	__le32 word[6];
	u8 raw[6 * sizeof(__le32) + HDCP2_MAX_TX_MSG];
};

/**
 * struct msm_dp_hdcp - HDCP transmitter
 * @aux: channel to the sink
 * @ahb_base: DP controller registers
 * @aux_base: DP AUX registers
 * @link_base: DP link registers
 * @sec_base: HDCP 1.x receiver registers
 * @work: authenticates the sink, then checks the link
 * @active: the stream is on
 * @version: major version of HDCP in use, 0 while not authenticated
 * @app: hdcp1 or hdcp2p2 TA
 * @srm: TA with the revocation list, which hdcp2p2 calls
 * @session: HDCP 2.2 session
 * @ctx: HDCP 2.2 transmitter
 * @repeater: the HDCP 2.2 sink is a repeater
 * @type: HDCP 2.2 content type that the content asks for
 * @sent_type: HDCP 2.2 content type that the sink knows
 * @msg: next HDCP 2.2 message to the sink, starting with its ID
 * @msg_len: length of @msg
 */
struct msm_dp_hdcp {
	struct drm_dp_aux *aux;
	void __iomem *ahb_base;
	void __iomem *aux_base;
	void __iomem *link_base;
	void __iomem *sec_base;
	struct delayed_work work;
	bool active;
	unsigned int version;
	struct qcom_qseecom_app *app;
	struct qcom_qseecom_app *srm;
	u32 session;
	u32 ctx;
	bool repeater;
	u8 type;
	u8 sent_type;
	u8 msg[HDCP2_MAX_TX_MSG];
	size_t msg_len;
};

/* A message is sent in the DPCD without its ID. @reply is what the sink answers with. */
static const struct hdcp2_msg {
	unsigned int offset;
	u16 len;
	u16 timeout_ms;
	u8 ready;
	u8 reply;
} hdcp2_msgs[] = {
	[HDCP_2_2_AKE_INIT] = {
		DP_HDCP_2_2_AKE_INIT_OFFSET, 11, .reply = HDCP_2_2_AKE_SEND_CERT },
	[HDCP_2_2_AKE_SEND_CERT] = {
		DP_HDCP_2_2_AKE_SEND_CERT_OFFSET, 533, HDCP_2_2_CERT_TIMEOUT_MS },
	[HDCP_2_2_AKE_NO_STORED_KM] = {
		DP_HDCP_2_2_AKE_NO_STORED_KM_OFFSET, 128, .reply = HDCP_2_2_AKE_SEND_HPRIME },
	[HDCP_2_2_AKE_STORED_KM] = {
		DP_HDCP_2_2_AKE_STORED_KM_OFFSET, 32, .reply = HDCP_2_2_AKE_SEND_HPRIME },
	[HDCP_2_2_AKE_SEND_HPRIME] = {
		DP_HDCP_2_2_AKE_SEND_HPRIME_OFFSET, 32, HDCP_2_2_HPRIME_NO_PAIRED_TIMEOUT_MS,
		HDCP_2_2_DP_RXSTATUS_H_PRIME(~0) },
	[HDCP_2_2_AKE_SEND_PAIRING_INFO] = {
		DP_HDCP_2_2_AKE_SEND_PAIRING_INFO_OFFSET, 16, HDCP_2_2_PAIRING_TIMEOUT_MS,
		HDCP_2_2_DP_RXSTATUS_PAIRING(~0) },
	[HDCP_2_2_LC_INIT] = {
		DP_HDCP_2_2_LC_INIT_OFFSET, 8, .reply = HDCP_2_2_LC_SEND_LPRIME },
	[HDCP_2_2_LC_SEND_LPRIME] = {
		DP_HDCP_2_2_LC_SEND_LPRIME_OFFSET, 32, HDCP_2_2_DP_LPRIME_TIMEOUT_MS },
	[HDCP_2_2_SKE_SEND_EKS] = {
		DP_HDCP_2_2_SKE_SEND_EKS_OFFSET, 24 },
	[HDCP_2_2_REP_SEND_RECVID_LIST] = {
		DP_HDCP_2_2_REP_SEND_RECVID_LIST_OFFSET, 176, HDCP_2_2_RECVID_LIST_TIMEOUT_MS,
		HDCP_2_2_DP_RXSTATUS_READY(~0) },
	[HDCP_2_2_REP_SEND_ACK] = {
		DP_HDCP_2_2_REP_SEND_ACK_OFFSET, 16 },
	[HDCP_2_2_REP_STREAM_MANAGE] = {
		DP_HDCP_2_2_REP_STREAM_MANAGE_OFFSET, 128, .reply = HDCP_2_2_REP_STREAM_READY },
	[HDCP_2_2_REP_STREAM_READY] = {
		DP_HDCP_2_2_REP_STREAM_READY_OFFSET, 32, HDCP_2_2_STREAM_READY_TIMEOUT_MS },
};

static int hdcp_read(struct msm_dp_hdcp *hdcp, unsigned int offset, u8 *buf, size_t len)
{
	int ret = 0;

	for (size_t i = 0; i < len && !ret; i += DP_AUX_MAX_PAYLOAD_BYTES)
		ret = drm_dp_dpcd_read_data(hdcp->aux, offset + i, buf + i,
					    min(len - i, DP_AUX_MAX_PAYLOAD_BYTES));

	return ret;
}

static int hdcp_write(struct msm_dp_hdcp *hdcp, unsigned int offset, u8 *buf, size_t len)
{
	int ret = 0;

	for (size_t i = 0; i < len && !ret; i += DP_AUX_MAX_PAYLOAD_BYTES)
		ret = drm_dp_dpcd_write_data(hdcp->aux, offset + i, buf + i,
					     min(len - i, DP_AUX_MAX_PAYLOAD_BYTES));

	return ret;
}

/* Waits for one of the bits in a status byte of the sink. */
static int hdcp_wait_sink(struct msm_dp_hdcp *hdcp, unsigned int offset, u8 mask,
			  unsigned int timeout_ms)
{
	u8 status;
	int ret, err;

	err = read_poll_timeout(drm_dp_dpcd_read_byte, ret,
				ret || (status & mask) || !READ_ONCE(hdcp->active),
				HDCP_POLL_US, timeout_ms * USEC_PER_MSEC, false,
				hdcp->aux, offset, &status);
	if (!READ_ONCE(hdcp->active))
		return -ECANCELED;

	return ret ?: err;
}

static int hdcp2_cmd(struct msm_dp_hdcp *hdcp, u32 cmd, u32 arg, u32 *result)
{
	struct hdcp2_req req = { cpu_to_le32(cmd), cpu_to_le32(arg) };
	struct hdcp2_rsp rsp;
	int ret;

	ret = qcom_qseecom_app_cmd(hdcp->app, &req, sizeof(req), &rsp, sizeof(rsp));
	if (ret)
		return ret;
	if (rsp.status) {
		drm_dbg_dp(hdcp->aux->drm_dev, "HDCP 2.2 command %#x: status %u\n",
			   cmd, le32_to_cpu(rsp.status));
		return -EPROTO;
	}
	if (result)
		*result = le32_to_cpu(rsp.arg);

	return 0;
}

/* Sends a request which the TA answers with the next message to the sink. */
static int hdcp2_request_msg(struct msm_dp_hdcp *hdcp, const void *req, size_t len,
			     unsigned int header_words)
{
	union hdcp2_msg_rsp rsp;
	int ret;

	ret = qcom_qseecom_app_cmd(hdcp->app, req, len, &rsp, sizeof(rsp));
	if (ret)
		return ret;

	hdcp->msg_len = le32_to_cpu(rsp.word[header_words - 1]);
	if (rsp.word[0] || hdcp->msg_len > sizeof(hdcp->msg)) {
		drm_dbg_dp(hdcp->aux->drm_dev, "HDCP 2.2 request %#x: status %u, length %zu\n",
			   le32_to_cpu(*(__le32 *)req), le32_to_cpu(rsp.word[0]), hdcp->msg_len);
		return -EPROTO;
	}
	memcpy(hdcp->msg, rsp.raw + header_words * sizeof(__le32), hdcp->msg_len);

	if (*(__le32 *)req == cpu_to_le32(HDCP2_RECEIVED) &&
	    le32_to_cpu(rsp.word[4]) == HDCP2_WAIT_RECEIVER_IDS)
		hdcp->repeater = true;

	return 0;
}

/* Hands a message of the sink to the TA. */
static int hdcp2_receive(struct msm_dp_hdcp *hdcp, u8 id)
{
	const struct hdcp2_msg *msg = &hdcp2_msgs[id];
	struct hdcp2_received req = {
		.cmd = cpu_to_le32(HDCP2_RECEIVED),
		.ctx = cpu_to_le32(hdcp->ctx),
		.len = cpu_to_le32(msg->len + 1),
		.msg = { id },
	};
	int ret = 0;

	if (msg->ready)
		ret = hdcp_wait_sink(hdcp, DP_HDCP_2_2_REG_RXSTATUS_OFFSET, msg->ready,
				     msg->timeout_ms);
	else
		msleep(msg->timeout_ms);
	if (!ret)
		ret = hdcp_read(hdcp, msg->offset, req.msg + 1, msg->len);

	return ret ?: hdcp2_request_msg(hdcp, &req, sizeof(req), 6);
}

/* Sends the message of the TA. The TA answers the reply of the sink with the next one. */
static int hdcp2_send(struct msm_dp_hdcp *hdcp, u8 id)
{
	const struct hdcp2_msg *msg = &hdcp2_msgs[id];
	int ret;

	if (!READ_ONCE(hdcp->active))
		return -ECANCELED;
	if (hdcp->msg[0] != id || hdcp->msg_len > msg->len + 1)
		return -EPROTO;

	ret = hdcp_write(hdcp, msg->offset, hdcp->msg + 1, hdcp->msg_len - 1);
	if (!ret && msg->reply)
		ret = hdcp2_receive(hdcp, msg->reply);

	return ret;
}

static int hdcp2_acknowledge_receivers(struct msm_dp_hdcp *hdcp)
{
	return hdcp2_receive(hdcp, HDCP_2_2_REP_SEND_RECVID_LIST) ?:
	       hdcp2_send(hdcp, HDCP_2_2_REP_SEND_ACK);
}

static int hdcp2_send_type(struct msm_dp_hdcp *hdcp)
{
	struct hdcp2_req req = { cpu_to_le32(HDCP2_QUERY_STREAM), cpu_to_le32(hdcp->ctx) };
	int ret;

	hdcp->sent_type = READ_ONCE(hdcp->type);
	if (!hdcp->repeater)
		return drm_dp_dpcd_write_byte(hdcp->aux, DP_HDCP_2_2_REG_STREAM_TYPE_OFFSET,
					      hdcp->sent_type);

	ret = hdcp2_request_msg(hdcp, &req, sizeof(req), 4);
	/* The TA repeats the message until the sink confirms it. */
	do {
		ret = ret ?: hdcp2_send(hdcp, HDCP_2_2_REP_STREAM_MANAGE);
	} while (!ret && hdcp->msg_len);

	return ret;
}

static int hdcp2_authenticate(struct msm_dp_hdcp *hdcp)
{
	struct hdcp2_req req = { cpu_to_le32(HDCP2_START_AUTH) };
	bool no_stored_km;
	int ret;

	hdcp->app = qcom_qseecom_app_start("hdcp2p2");
	if (IS_ERR(hdcp->app))
		return PTR_ERR(hdcp->app);
	hdcp->version = 2;
	hdcp->session = 0;
	hdcp->ctx = 0;
	hdcp->repeater = false;
	hdcp->srm = qcom_qseecom_app_start("hdcpsrm");
	if (IS_ERR(hdcp->srm))
		return PTR_ERR(hdcp->srm);

	ret = hdcp2_cmd(hdcp, HDCP2_INIT, HDCP2_CLIENT_VERSION, NULL);
	if (ret)
		return ret;
	ret = hdcp2_cmd(hdcp, HDCP2_VERIFY_KEY, 0, NULL);
	if (ret == -EPROTO) {
		drm_info(hdcp->aux->drm_dev, "no HDCP 2.2 key in this device\n");
		return -EOPNOTSUPP;
	}

	ret = ret ?: hdcp2_cmd(hdcp, HDCP2_SESSION_INIT, HDCP2_DEVICE_DP, &hdcp->session) ?:
	      hdcp2_cmd(hdcp, HDCP2_TX_INIT, hdcp->session, &hdcp->ctx);
	if (ret)
		return ret;

	req.arg = cpu_to_le32(hdcp->ctx);
	ret = hdcp2_request_msg(hdcp, &req, sizeof(req), 5) ?:
	      hdcp2_send(hdcp, HDCP_2_2_AKE_INIT);
	if (ret)
		return ret;

	no_stored_km = hdcp->msg[0] == HDCP_2_2_AKE_NO_STORED_KM;
	ret = hdcp2_send(hdcp, no_stored_km ? HDCP_2_2_AKE_NO_STORED_KM :
					      HDCP_2_2_AKE_STORED_KM);
	if (!ret && no_stored_km)
		ret = hdcp2_receive(hdcp, HDCP_2_2_AKE_SEND_PAIRING_INFO);
	do {
		ret = ret ?: hdcp2_send(hdcp, HDCP_2_2_LC_INIT);
	} while (!ret && hdcp->msg[0] == HDCP_2_2_LC_INIT);

	ret = ret ?: hdcp2_send(hdcp, HDCP_2_2_SKE_SEND_EKS);
	if (!ret && hdcp->repeater)
		ret = hdcp2_acknowledge_receivers(hdcp);
	ret = ret ?: hdcp2_send_type(hdcp);
	if (ret)
		return ret;

	msleep(HDCP_2_2_DELAY_BEFORE_ENCRYPTION_EN + 100);
	return hdcp2_cmd(hdcp, HDCP2_SET_HW_KEY, hdcp->ctx, NULL);
}

static int hdcp2_check_link(struct msm_dp_hdcp *hdcp)
{
	u8 status;
	int ret;

	ret = drm_dp_dpcd_read_byte(hdcp->aux, DP_HDCP_2_2_REG_RXSTATUS_OFFSET, &status);
	if (ret)
		return ret;
	if (HDCP_2_2_DP_RXSTATUS_REAUTH_REQ(status) || HDCP_2_2_DP_RXSTATUS_LINK_FAILED(status))
		return -ENOLINK;
	if (hdcp->repeater && HDCP_2_2_DP_RXSTATUS_READY(status))
		ret = hdcp2_acknowledge_receivers(hdcp);
	if (!ret && hdcp->sent_type != READ_ONCE(hdcp->type))
		ret = hdcp2_send_type(hdcp);

	return ret;
}

static int hdcp1_wait(struct msm_dp_hdcp *hdcp, unsigned int reg, u32 mask, u32 value)
{
	u32 status;
	int ret;

	ret = readl_poll_timeout(hdcp->ahb_base + reg, status,
				 value ? (status & mask) == value : status & mask,
				 HDCP_POLL_US, HDCP_POLL_TIMEOUT_US);

	return READ_ONCE(hdcp->active) ? ret : -ECANCELED;
}

static int hdcp1_set_key(struct msm_dp_hdcp *hdcp)
{
	const __le32 req = cpu_to_le32(HDCP1_SET_KEY);
	struct {
		__le32 cmd;
		__le32 ret;
		__be32 aksv[2];
	} rsp;
	int ret;

	ret = qcom_qseecom_app_cmd(hdcp->app, &req, sizeof(req), &rsp, sizeof(rsp));
	if (ret)
		return ret;
	if (rsp.ret) {
		drm_info(hdcp->aux->drm_dev, "no HDCP 1.x key in this device\n");
		return -EOPNOTSUPP;
	}

	writel(be32_to_cpu(rsp.aksv[1]), hdcp->aux_base + DP_HDCP_SW_LOWER_AKSV);
	writel(be32_to_cpu(rsp.aksv[0]), hdcp->aux_base + DP_HDCP_SW_UPPER_AKSV);
	return 0;
}

/* The first read returns the previous value. */
static u32 hdcp1_read_an(struct msm_dp_hdcp *hdcp, unsigned int reg)
{
	readl(hdcp->ahb_base + reg);
	udelay(1);
	return readl(hdcp->ahb_base + reg);
}

static int hdcp1_exchange_keys(struct msm_dp_hdcp *hdcp)
{
	__le32 an[2], aksv[2], bksv[2] = {};
	int ret;

	ret = hdcp1_wait(hdcp, DP_HDCP_STATUS, HDCP1_KEYS,
			 FIELD_PREP(HDCP1_KEYS, HDCP1_KEYS_VALID));
	if (ret)
		return ret;

	/* No optional features */
	writel(0, hdcp->aux_base + DP_HDCP_RCVPORT_DATA4);
	ret = hdcp1_wait(hdcp, DP_HDCP_STATUS, HDCP1_AN_READY, 0);
	if (ret)
		return ret;
	msleep(20);

	an[0] = cpu_to_le32(hdcp1_read_an(hdcp, DP_HDCP_RCVPORT_DATA5));
	an[1] = cpu_to_le32(hdcp1_read_an(hdcp, DP_HDCP_RCVPORT_DATA6));
	aksv[0] = cpu_to_le32(readl(hdcp->aux_base + DP_HDCP_RCVPORT_DATA3));
	aksv[1] = cpu_to_le32(readl(hdcp->aux_base + DP_HDCP_RCVPORT_DATA4));

	ret = hdcp_read(hdcp, DP_AUX_HDCP_BKSV, (u8 *)bksv, DRM_HDCP_KSV_LEN);
	if (ret)
		return ret;
	if (hweight32(bksv[0]) + hweight32(bksv[1]) != 20)
		return -EINVAL;
	writel(le32_to_cpu(bksv[0]), hdcp->sec_base + HDCP_SEC_DP_TZ_HV_HLOS_HDCP_RCVPORT_DATA0);
	writel(le32_to_cpu(bksv[1]), hdcp->sec_base + HDCP_SEC_DP_TZ_HV_HLOS_HDCP_RCVPORT_DATA1);

	return hdcp_write(hdcp, DP_AUX_HDCP_AN, (u8 *)an, DRM_HDCP_AN_LEN) ?:
	       hdcp_write(hdcp, DP_AUX_HDCP_AKSV, (u8 *)aksv, DRM_HDCP_KSV_LEN);
}

static int hdcp1_verify_r0(struct msm_dp_hdcp *hdcp)
{
	__le16 r0;
	u32 status;
	int ret;

	ret = hdcp1_wait(hdcp, DP_HDCP_STATUS, HDCP1_R0_READY, 0) ?:
	      hdcp_wait_sink(hdcp, DP_AUX_HDCP_BSTATUS, DP_BSTATUS_R0_PRIME_READY, 500);
	if (ret)
		return ret;

	for (int i = 0; i < 3; i++) {
		ret = hdcp_read(hdcp, DP_AUX_HDCP_RI_PRIME, (u8 *)&r0, DRM_HDCP_RI_LEN);
		if (ret)
			return ret;
		writel(le16_to_cpu(r0), hdcp->ahb_base + DP_HDCP_RCVPORT_DATA2_0);
		ret = readl_poll_timeout(hdcp->ahb_base + DP_HDCP_STATUS, status,
					 status & HDCP1_R0_MATCH, 1, 10);
		if (!ret)
			return 0;
	}

	return ret;
}

/* The hardware compares the hash of the KSV list with V' of the repeater. */
static int hdcp1_verify_v(struct msm_dp_hdcp *hdcp, const u8 *ksv, size_t len)
{
	__le32 v[DRM_HDCP_V_PRIME_NUM_PARTS];
	int ret;

	ret = hdcp_read(hdcp, DP_AUX_HDCP_V_PRIME(0), (u8 *)v, sizeof(v));
	if (ret)
		return ret;
	for (int i = 0; i < DRM_HDCP_V_PRIME_NUM_PARTS; i++)
		writel(le32_to_cpu(v[i]), hdcp->sec_base +
		       HDCP_SEC_DP_TZ_HV_HLOS_HDCP_RCVPORT_DATA7 + i * sizeof(u32));

	writel(1, hdcp->sec_base + HDCP_SEC_DP_TZ_HV_HLOS_HDCP_SHA_CTRL);
	writel(0, hdcp->sec_base + HDCP_SEC_DP_TZ_HV_HLOS_HDCP_SHA_CTRL);
	for (size_t i = 0; i < len; i++) {
		bool last = i == len - 1;

		writel(ksv[i] << 16 | last, hdcp->sec_base + HDCP_SEC_DP_TZ_HV_HLOS_HDCP_SHA_DATA);
		if (!last && i % 64 == 63) {
			ret = hdcp1_wait(hdcp, DP_HDCP_SHA_STATUS, HDCP1_SHA_BLOCK_DONE, 0);
			if (ret)
				return ret;
		}
	}

	return hdcp1_wait(hdcp, DP_HDCP_SHA_STATUS, HDCP1_SHA_DONE, 0) ?:
	       hdcp1_wait(hdcp, DP_HDCP_STATUS, HDCP1_V_MATCH, 0);
}

static int hdcp1_authenticate_repeater(struct msm_dp_hdcp *hdcp, u8 bcaps)
{
	u8 ksv[HDCP1_MAX_DEVICES * DRM_HDCP_KSV_LEN];
	u8 binfo[DRM_HDCP_BSTATUS_LEN];
	size_t len;
	int ret;

	ret = hdcp_wait_sink(hdcp, DP_AUX_HDCP_BSTATUS, DP_BSTATUS_READY, 5000) ?:
	      hdcp_read(hdcp, DP_AUX_HDCP_BINFO, binfo, sizeof(binfo));
	if (ret)
		return ret;
	if (DRM_HDCP_MAX_DEVICE_EXCEEDED(binfo[0]) || DRM_HDCP_MAX_CASCADE_EXCEEDED(binfo[1]))
		return -E2BIG;
	len = DRM_HDCP_NUM_DOWNSTREAM(binfo[0]) * DRM_HDCP_KSV_LEN;
	if (!len)
		return 0;

	writel(bcaps | binfo[0] << 8 | binfo[1] << 16,
	       hdcp->sec_base + HDCP_SEC_DP_TZ_HV_HLOS_HDCP_RCVPORT_DATA12);
	/* The address of the FIFO does not advance; 15 bytes are three whole KSVs. */
	for (size_t i = 0; i < len; i += 15) {
		ret = drm_dp_dpcd_read_data(hdcp->aux, DP_AUX_HDCP_KSV_FIFO, ksv + i,
					    min(len - i, 15));
		if (ret)
			return ret;
	}

	for (int i = 0; i < 3; i++) {
		ret = hdcp1_verify_v(hdcp, ksv, len);
		if (!ret)
			break;
	}

	return ret;
}

static int hdcp1_authenticate(struct msm_dp_hdcp *hdcp, u8 bcaps)
{
	int ret;

	hdcp->app = qcom_qseecom_app_start("hdcp1");
	if (IS_ERR(hdcp->app))
		return PTR_ERR(hdcp->app);
	hdcp->version = 1;

	ret = hdcp1_set_key(hdcp);
	if (ret)
		return ret;

	/* Seed of the random number An */
	writel(0xb1ffb0ff, hdcp->link_base + DP_HDCP_ENTROPY_CTRL0);
	writel(0xf00dface, hdcp->link_base + DP_HDCP_ENTROPY_CTRL1);
	writel(1, hdcp->ahb_base + DP_HDCP_CTRL);
	writel(bcaps, hdcp->sec_base + HDCP_SEC_DP_TZ_HV_HLOS_HDCP_RCVPORT_DATA12);

	ret = hdcp1_exchange_keys(hdcp) ?: hdcp1_verify_r0(hdcp);
	if (!ret && (bcaps & DP_BCAPS_REPEATER_PRESENT))
		ret = hdcp1_authenticate_repeater(hdcp, bcaps);

	return ret;
}

static int hdcp1_check_link(struct msm_dp_hdcp *hdcp)
{
	u8 status;
	int ret;

	ret = drm_dp_dpcd_read_byte(hdcp->aux, DP_AUX_HDCP_BSTATUS, &status);
	if (!ret && (status & (DP_BSTATUS_REAUTH_REQ | DP_BSTATUS_LINK_FAILURE)))
		ret = -ENOLINK;

	return ret;
}

static void hdcp1_disable(struct msm_dp_hdcp *hdcp)
{
	u32 reset = readl(hdcp->ahb_base + REG_DP_SW_RESET);

	writel(reset | HDCP1_SW_RESET, hdcp->ahb_base + REG_DP_SW_RESET);
	writel(0, hdcp->ahb_base + DP_HDCP_CTRL);
	writel(reset & ~HDCP1_SW_RESET, hdcp->ahb_base + REG_DP_SW_RESET);
}

static void hdcp_disable(struct msm_dp_hdcp *hdcp)
{
	if (hdcp->version == 1) {
		hdcp1_disable(hdcp);
	} else if (hdcp->version == 2) {
		hdcp2_cmd(hdcp, HDCP2_TX_DEINIT, hdcp->ctx, NULL);
		hdcp2_cmd(hdcp, HDCP2_SESSION_DEINIT, hdcp->session, NULL);
		hdcp2_cmd(hdcp, HDCP2_DEINIT, 0, NULL);
		if (!IS_ERR(hdcp->srm))
			qcom_qseecom_app_stop(hdcp->srm);
	} else {
		return;
	}
	qcom_qseecom_app_stop(hdcp->app);
	hdcp->version = 0;
}

static int hdcp_authenticate(struct msm_dp_hdcp *hdcp)
{
	u8 rxcaps[HDCP_2_2_RXCAPS_LEN], bcaps;
	int ret, ret2 = -EOPNOTSUPP;

	ret = hdcp_read(hdcp, DP_HDCP_2_2_REG_RX_CAPS_OFFSET, rxcaps, sizeof(rxcaps));
	if (!ret && rxcaps[0] == HDCP_2_2_RX_CAPS_VERSION_VAL &&
	    HDCP_2_2_DP_HDCP_CAPABLE(rxcaps[2])) {
		ret2 = hdcp2_authenticate(hdcp);
		if (!ret2)
			return 0;
		drm_dbg_dp(hdcp->aux->drm_dev, "HDCP 2.2 failed: %d\n", ret2);
		hdcp_disable(hdcp);
	}

	ret = drm_dp_dpcd_read_byte(hdcp->aux, DP_AUX_HDCP_BCAPS, &bcaps);
	if (ret)
		return ret;

	ret = bcaps & DP_BCAPS_HDCP_CAPABLE ? hdcp1_authenticate(hdcp, bcaps) : -EOPNOTSUPP;
	/* Without HDCP 1.x, a failure of HDCP 2.2 decides about another attempt. */
	return ret == -EOPNOTSUPP ? ret2 : ret;
}

static void hdcp_work(struct work_struct *work)
{
	struct msm_dp_hdcp *hdcp = container_of(to_delayed_work(work), struct msm_dp_hdcp, work);
	unsigned int delay = DRM_HDCP2_CHECK_PERIOD_MS;
	int ret;

	if (hdcp->version) {
		ret = hdcp->version == 2 ? hdcp2_check_link(hdcp) : hdcp1_check_link(hdcp);
	} else {
		ret = hdcp_authenticate(hdcp);
		if (!ret)
			drm_info(hdcp->aux->drm_dev, "HDCP %s authenticated\n",
				 hdcp->version == 2 ? "2.2" : "1.x");
	}

	if (ret) {
		drm_dbg_dp(hdcp->aux->drm_dev, "HDCP failed: %d\n", ret);
		hdcp_disable(hdcp);
		if (ret == -EOPNOTSUPP)
			return;
		delay = HDCP_RETRY_MS;
	}
	queue_delayed_work(system_long_wq, &hdcp->work, msecs_to_jiffies(delay));
}

void msm_dp_hdcp_start(struct msm_dp_hdcp *hdcp)
{
	if (!hdcp)
		return;

	WRITE_ONCE(hdcp->active, true);
	queue_delayed_work(system_long_wq, &hdcp->work, msecs_to_jiffies(HDCP_START_DELAY_MS));
}

void msm_dp_hdcp_stop(struct msm_dp_hdcp *hdcp)
{
	if (!hdcp)
		return;

	WRITE_ONCE(hdcp->active, false);
	cancel_delayed_work_sync(&hdcp->work);
	hdcp_disable(hdcp);
}

/* The composer passes on the HDCP level of the content: 0 none, 1 any version, 2 HDCP 2.2 type 1 */
static ssize_t min_level_change_store(struct device *dev, struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct msm_dp_hdcp *hdcp = dev_get_drvdata(dev);
	unsigned int level;
	int ret;

	ret = kstrtouint(buf, 10, &level);
	if (ret)
		return ret;

	WRITE_ONCE(hdcp->type, level == 2 ? HDCP_STREAM_TYPE1 : HDCP_STREAM_TYPE0);
	return count;
}
static DEVICE_ATTR_WO(min_level_change);

static struct attribute *hdcp_attrs[] = {
	&dev_attr_min_level_change.attr,
	NULL
};
ATTRIBUTE_GROUPS(hdcp);

static const struct class hdcp_class = {
	.name = "hdcp",
	.dev_groups = hdcp_groups,
};

static void hdcp_remove_class(void *data)
{
	device_destroy(&hdcp_class, MKDEV(0, 0));
	class_unregister(&hdcp_class);
}

/**
 * msm_dp_hdcp_get() - set up HDCP for a DP controller
 * @pdev: DP controller
 * @aux: channel to the sink
 * @ahb_base: DP controller registers
 * @aux_base: DP AUX registers
 * @link_base: DP link registers
 *
 * Return: a handle, NULL if the device has no HDCP registers, or an ERR_PTR().
 */
struct msm_dp_hdcp *msm_dp_hdcp_get(struct platform_device *pdev, struct drm_dp_aux *aux,
				    void __iomem *ahb_base, void __iomem *aux_base,
				    void __iomem *link_base)
{
	struct msm_dp_hdcp *hdcp;
	struct device *dev;
	int ret;

	if (!platform_get_resource_byname(pdev, IORESOURCE_MEM, "hdcp"))
		return NULL;

	hdcp = devm_kzalloc(&pdev->dev, sizeof(*hdcp), GFP_KERNEL);
	if (!hdcp)
		return ERR_PTR(-ENOMEM);
	hdcp->sec_base = devm_platform_ioremap_resource_byname(pdev, "hdcp");
	if (IS_ERR(hdcp->sec_base))
		return ERR_CAST(hdcp->sec_base);

	hdcp->aux = aux;
	hdcp->ahb_base = ahb_base;
	hdcp->aux_base = aux_base;
	hdcp->link_base = link_base;
	INIT_DELAYED_WORK(&hdcp->work, hdcp_work);

	ret = class_register(&hdcp_class) ?:
	      devm_add_action_or_reset(&pdev->dev, hdcp_remove_class, NULL);
	if (ret)
		return ERR_PTR(ret);
	dev = device_create(&hdcp_class, NULL, MKDEV(0, 0), hdcp, "msm_hdcp");

	return IS_ERR(dev) ? ERR_CAST(dev) : hdcp;
}
