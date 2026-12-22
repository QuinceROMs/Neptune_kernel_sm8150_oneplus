// SPDX-License-Identifier: GPL-2.0-only
/*
 * I2C bus for the devices on a CCI master which have their own I2C driver.
 */

#include <linux/i2c.h>
#include <linux/unaligned.h>

#include "cam_cci_core.h"
#include "cam_cci_i2c.h"

#define CAM_CCI_I2C_MAX_PAYLOAD		256

struct cam_cci_i2c {
	struct i2c_adapter adapter;
	struct v4l2_subdev *sd;
	struct cam_sensor_cci_client client;
	struct cam_sensor_i2c_reg_array regs[CAM_CCI_I2C_MAX_PAYLOAD];
};

static const struct i2c_adapter_quirks cam_cci_bus_quirks = {
	.flags = I2C_AQ_COMB_WRITE_THEN_READ,
	.max_write_len = sizeof(__be16) + CAM_CCI_I2C_MAX_PAYLOAD,
	.max_read_len = CAM_CCI_I2C_MAX_PAYLOAD,
	.max_comb_1st_msg_len = sizeof(__be16),
	.max_comb_2nd_msg_len = CAM_CCI_I2C_MAX_PAYLOAD,
};

static int cam_cci_bus_cmd(struct cam_cci_i2c *bus, struct cam_cci_ctrl *ctrl,
			   enum cam_cci_cmd_type cmd)
{
	ctrl->cmd = cmd;
	ctrl->cci_info = &bus->client;

	return cam_cci_core_cfg(bus->sd, ctrl);
}

static int cam_cci_bus_read(struct cam_cci_i2c *bus, u16 reg,
			    const struct i2c_msg *msg)
{
	struct cam_cci_ctrl ctrl = {
		.cfg.cci_i2c_read_cfg = {
			.addr = reg,
			.addr_type = CAMERA_SENSOR_I2C_TYPE_WORD,
			.data_type = CAMERA_SENSOR_I2C_TYPE_BYTE,
			.data = msg->buf,
			.num_byte = msg->len,
		},
	};

	return cam_cci_bus_cmd(bus, &ctrl, MSM_CCI_I2C_READ);
}

static int cam_cci_bus_write(struct cam_cci_i2c *bus, u16 reg,
			     const struct i2c_msg *msg)
{
	struct cam_cci_ctrl ctrl = {
		.cfg.cci_i2c_write_cfg = {
			.reg_setting = bus->regs,
			.addr_type = CAMERA_SENSOR_I2C_TYPE_WORD,
			.data_type = CAMERA_SENSOR_I2C_TYPE_BYTE,
			.size = msg->len - sizeof(__be16),
		},
	};

	for (int i = 0; i < msg->len - sizeof(__be16); i++)
		bus->regs[i] = (struct cam_sensor_i2c_reg_array){
			.reg_addr = reg + i,
			.reg_data = msg->buf[sizeof(__be16) + i],
		};

	return cam_cci_bus_cmd(bus, &ctrl, MSM_CCI_I2C_WRITE);
}

/* CCI addresses registers itself, so every transfer has to start with one. */
static int cam_cci_bus_xfer(struct i2c_adapter *adapter, struct i2c_msg *msgs,
			    int num)
{
	struct cam_cci_i2c *bus = i2c_get_adapdata(adapter);
	struct cam_cci_ctrl power = {};
	bool read = num == 2;
	u16 reg;
	int ret;

	if (num > 2 || msgs[0].flags & I2C_M_RD ||
	    (read ? msgs[0].len != sizeof(__be16) :
		    msgs[0].len <= sizeof(__be16)))
		return -EOPNOTSUPP;

	/* Counted by the CCI core: free while a camera session keeps it on. */
	ret = cam_cci_bus_cmd(bus, &power, MSM_CCI_INIT);
	if (ret)
		return ret;

	reg = get_unaligned_be16(msgs[0].buf);
	bus->client.sid = msgs[0].addr;
	ret = read ? cam_cci_bus_read(bus, reg, &msgs[1]) :
		     cam_cci_bus_write(bus, reg, &msgs[0]);

	cam_cci_bus_cmd(bus, &power, MSM_CCI_RELEASE);

	return ret < 0 ? ret : num;
}

static u32 cam_cci_bus_func(struct i2c_adapter *adapter)
{
	return I2C_FUNC_I2C;
}

static const struct i2c_algorithm cam_cci_bus_algo = {
	.xfer = cam_cci_bus_xfer,
	.functionality = cam_cci_bus_func,
};

int cam_cci_i2c_register(struct device *dev, struct cci_device *cci_dev)
{
	struct device_node *np __free(device_node) =
		of_get_child_by_name(dev->of_node, "i2c-bus");
	struct cam_cci_i2c *bus;
	u32 master;
	int ret;

	if (!np)
		return 0;

	ret = of_property_read_u32(np, "reg", &master);
	if (ret)
		return ret;
	if (master >= MASTER_MAX)
		return -EINVAL;

	bus = devm_kzalloc(dev, sizeof(*bus), GFP_KERNEL);
	if (!bus)
		return -ENOMEM;

	bus->sd = &cci_dev->v4l2_dev_str.sd;
	bus->client.cci_i2c_master = master;
	bus->client.i2c_freq_mode = I2C_FAST_PLUS_MODE;
	bus->client.retries = 3;

	bus->adapter.owner = THIS_MODULE;
	bus->adapter.algo = &cam_cci_bus_algo;
	bus->adapter.quirks = &cam_cci_bus_quirks;
	bus->adapter.dev.parent = dev;
	bus->adapter.dev.of_node = np;
	strscpy(bus->adapter.name, "Camera CCI");
	i2c_set_adapdata(&bus->adapter, bus);

	return devm_i2c_add_adapter(dev, &bus->adapter);
}
