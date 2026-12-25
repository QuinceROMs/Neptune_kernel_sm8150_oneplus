// SPDX-License-Identifier: GPL-2.0-only
/*
 * Firmware update of the Synaptics S3706 through its version 8 boot loader
 *
 * Copyright (C) 2018-2020 Oplus. All rights reserved.
 */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include "../rmi4/rmi_f34.h"
#include "synaptics_s3706.h"

#define S3706_PDT_START			0xe9
#define S3706_PDT_END			0xd0
#define S3706_PDT_ENTRY_SIZE		6

#define S3706_F01_QUERY_BUILD_ID	18
#define S3706_F01_CTRL_IRQ_ENABLE	1
#define S3706_SLEEP_MODE		GENMASK(1, 0)
#define S3706_NO_DOZE			BIT(2)

#define S3706_BOOTLOADER_VERSION	8
#define S3706_IN_BOOTLOADER		BIT(7)
#define S3706_FLASH_STATUS		GENMASK(4, 0)
/* Expected from the moment the flash is erased */
#define S3706_BAD_PARTITION_TABLE	8

#define S3706_MAX_WRITE			1024

struct s3706_image {
	const u8 *build;
	const u8 *code;
	const u8 *config;
	const u8 *flash_config;
	u32 code_size;
	u32 config_size;
	u32 flash_config_size;
};

struct s3706_loader {
	struct s3706 *ts;
	u8 f01_query;
	u8 f01_control;
	u8 query;
	u8 control;
	u8 data;
	u8 bootloader_id[2];
	u16 block_size;
	u16 payload_blocks;
	u16 table_blocks;
	u16 table_size;
};

static bool s3706_valid_checksum(const struct firmware *fw)
{
	u32 sum1 = 0xffff, sum2 = 0xffff;
	size_t i;

	for (i = sizeof(u32); i < fw->size; i += sizeof(u16)) {
		sum1 += get_unaligned_le16(fw->data + i);
		sum2 += sum1;
		sum1 = (sum1 & 0xffff) + (sum1 >> 16);
		sum2 = (sum2 & 0xffff) + (sum2 >> 16);
	}

	return get_unaligned_le32(fw->data) == ((sum2 << 16) | sum1);
}

static const u8 *s3706_container(const struct firmware *fw, u32 offset, u16 *id, u32 *len)
{
	const struct container_descriptor *desc;
	u32 start;

	if (offset > fw->size || fw->size - offset < sizeof(*desc))
		return NULL;
	desc = (const void *)(fw->data + offset);

	start = le32_to_cpu(desc->content_address);
	*id = le16_to_cpu(desc->container_id);
	*len = le32_to_cpu(desc->content_length);
	if (start > fw->size || *len > fw->size - start)
		return NULL;

	return fw->data + start;
}

static int s3706_parse_image(const struct firmware *fw, struct s3706_image *image)
{
	const struct image_header_10 *header = (const void *)fw->data;
	const u8 *table, *content;
	u32 bytes, len, offset;
	size_t i;
	u16 id;

	if (fw->size < sizeof(*header) || fw->size % 2 ||
	    header->major_header_version != IMAGE_HEADER_VERSION_10 || !s3706_valid_checksum(fw))
		return -EBADMSG;

	offset = le32_to_cpu(header->top_level_container_start_addr);
	table = s3706_container(fw, offset, &id, &bytes);
	if (!table || id != TOP_LEVEL_CONTAINER || bytes % sizeof(u32))
		return -EBADMSG;

	for (i = 0; i < bytes; i += sizeof(u32)) {
		offset = get_unaligned_le32(table + i);
		content = s3706_container(fw, offset, &id, &len);
		if (!content)
			return -EBADMSG;
		switch (id) {
		case GENERAL_INFORMATION_CONTAINER:
			if (len >= 7)
				image->build = content + 4;
			break;
		case UI_CONTAINER:
		case CORE_CODE_CONTAINER:
			image->code = content;
			image->code_size = len;
			break;
		case UI_CONFIG_CONTAINER:
		case CORE_CONFIG_CONTAINER:
			image->config = content;
			image->config_size = len;
			break;
		case FLASH_CONFIG_CONTAINER:
			image->flash_config = content;
			image->flash_config_size = len;
			break;
		}
	}

	return image->build && image->code_size && image->config_size >= CONFIG_ID_SIZE &&
	       image->flash_config_size ? 0 : -EBADMSG;
}

/* The boot loader has a page description table of its own. */
static int s3706_flash_scan(struct s3706_loader *loader)
{
	u8 entry[S3706_PDT_ENTRY_SIZE], irq_mask = 0, irqs = 0;
	bool found_f01 = false;
	int ret, reg;

	for (reg = S3706_PDT_START; reg > S3706_PDT_END; reg -= sizeof(entry)) {
		ret = s3706_read(loader->ts, reg, entry, sizeof(entry));
		if (ret)
			return ret;
		if (!entry[5])
			break;

		if (entry[5] == 0x01) {
			loader->f01_query = entry[0];
			loader->f01_control = entry[2];
			found_f01 = true;
		} else if (entry[5] == 0x34) {
			if (((entry[4] >> 5) & 3) != 2)
				return -ENODEV;
			loader->query = entry[0];
			loader->control = entry[2];
			loader->data = entry[3];
			irq_mask = (BIT(entry[4] & 7) - 1) << (irqs % 8);
		}
		irqs += entry[4] & 7;
	}
	if (!found_f01 || !irq_mask)
		return -ENODEV;

	return s3706_write_byte(loader->ts, loader->f01_control + S3706_F01_CTRL_IRQ_ENABLE,
				irq_mask);
}

static int s3706_flash_query(struct s3706_loader *loader)
{
	struct f34v7_query_1_7 queries;
	u8 size;
	int ret;

	ret = s3706_read(loader->ts, loader->query, &size, 1) ?:
	      s3706_read(loader->ts, loader->query + (size & 7) + 1, &queries, sizeof(queries));
	if (ret)
		return ret;

	loader->bootloader_id[0] = queries.bl_minor_revision;
	loader->bootloader_id[1] = queries.bl_major_revision;
	loader->block_size = le16_to_cpu(queries.block_size);
	loader->payload_blocks = le16_to_cpu(queries.payload_length);
	loader->table_blocks = le16_to_cpu(queries.flash_config_length);
	loader->table_size = hweight32(get_unaligned_le32(queries.partition_support)) *
			    sizeof(struct partition_table) + 2;
	if (queries.bl_major_revision != S3706_BOOTLOADER_VERSION ||
	    !loader->block_size || !loader->payload_blocks)
		return -ENODEV;
	return 0;
}

static bool s3706_flash_idle(struct s3706_loader *loader)
{
	u8 status, command;

	if (s3706_read(loader->ts, loader->data + V7_FLASH_STATUS_OFFSET, &status, 1) ||
	    s3706_read(loader->ts, loader->data + V7_COMMAND_OFFSET, &command, 1))
		return false;

	status &= S3706_FLASH_STATUS;
	return command == CMD_V7_IDLE && (!status || status == S3706_BAD_PARTITION_TABLE);
}

static int s3706_flash_wait(struct s3706_loader *loader)
{
	bool idle;

	return read_poll_timeout(s3706_flash_idle, idle, idle, 100,
				 F34_WRITE_WAIT_MS * USEC_PER_MSEC, true, loader);
}

/* Starts a transfer from the first block of a partition. */
static int s3706_flash_select(struct s3706_loader *loader, u8 partition)
{
	static const u8 first_block[2];

	return s3706_write_byte(loader->ts, loader->data + V7_PARTITION_ID_OFFSET, partition) ?:
	       s3706_write(loader->ts, loader->data + V7_BLOCK_NUMBER_OFFSET,
			   first_block, sizeof(first_block));
}

static int s3706_flash_transfer(struct s3706_loader *loader, u8 command, u16 blocks)
{
	__le16 length = cpu_to_le16(blocks);

	return s3706_write(loader->ts, loader->data + V7_TRANSFER_LENGTH_OFFSET,
			   &length, sizeof(length)) ?:
	       s3706_write_byte(loader->ts, loader->data + V7_COMMAND_OFFSET, command);
}

/* The boot loader wants these commands in one write that ends with its version. */
static int s3706_flash_command(struct s3706_loader *loader, u8 partition, u8 command)
{
	struct f34v7_data_1_5 data = {
		.partition_id = partition,
		.command = command,
		.payload = { loader->bootloader_id[0], loader->bootloader_id[1] },
	};

	return s3706_write(loader->ts, loader->data + V7_PARTITION_ID_OFFSET, &data, sizeof(data));
}

static int s3706_flash_write(struct s3706_loader *loader, u8 partition, const u8 *data, u32 size)
{
	u32 payload = loader->payload_blocks * loader->block_size;
	int ret;

	ret = s3706_flash_select(loader, partition);
	while (!ret && size) {
		u32 left = min(size, payload);

		ret = s3706_flash_transfer(loader, CMD_V7_WRITE, left / loader->block_size);
		size -= left;
		while (!ret && left) {
			u32 len = min(left, S3706_MAX_WRITE);

			ret = s3706_write(loader->ts, loader->data + V7_PAYLOAD_OFFSET, data, len);
			data += len;
			left -= len;
		}
		ret = ret ?: s3706_flash_wait(loader);
	}
	return ret;
}

/* The image has to divide the flash like the firmware that is running. */
static int s3706_check_partitions(struct s3706_loader *loader, const struct s3706_image *image)
{
	u8 *table __free(kfree) = kmalloc(loader->table_size, GFP_KERNEL);
	int ret;

	if (!table)
		return -ENOMEM;
	if (loader->table_size > image->flash_config_size)
		return -EINVAL;

	ret = s3706_flash_select(loader, FLASH_CONFIG_PARTITION) ?:
	      s3706_flash_transfer(loader, CMD_V7_READ, loader->table_blocks);
	if (ret)
		return ret;
	msleep(20);
	ret = s3706_flash_wait(loader) ?:
	      s3706_read(loader->ts, loader->data + V7_PAYLOAD_OFFSET, table, loader->table_size);
	if (ret)
		return ret;

	return memcmp(table, image->flash_config, loader->table_size) ? -EINVAL : 0;
}

static int s3706_enter_bootloader(struct s3706_loader *loader)
{
	u8 status, control;
	int ret;

	ret = s3706_read(loader->ts, loader->data + V7_FLASH_STATUS_OFFSET, &status, 1);
	if (ret || (status & S3706_IN_BOOTLOADER))
		return ret;

	msleep(20);
	ret = s3706_flash_command(loader, BOOTLOADER_PARTITION, CMD_V7_ENTER_BL);
	if (ret)
		return ret;
	msleep(1000);
	ret = s3706_flash_wait(loader) ?:
	      s3706_read(loader->ts, loader->data + V7_FLASH_STATUS_OFFSET, &status, 1);
	if (ret)
		return ret;
	if (!(status & S3706_IN_BOOTLOADER))
		return -EIO;

	ret = s3706_flash_scan(loader) ?:
	      s3706_flash_query(loader) ?:
	      s3706_read(loader->ts, loader->f01_control, &control, 1);
	if (ret)
		return ret;
	control = (control & ~S3706_SLEEP_MODE) | S3706_NO_DOZE;
	ret = s3706_write_byte(loader->ts, loader->f01_control, control);
	msleep(20);
	return ret;
}

static int s3706_program(struct s3706_loader *loader, const struct s3706_image *image)
{
	int ret;

	ret = s3706_enter_bootloader(loader) ?:
	      s3706_flash_command(loader, CORE_CODE_PARTITION, CMD_V7_ERASE_AP);
	if (ret)
		return ret;
	msleep(F34_ERASE_WAIT_MS);
	ret = s3706_flash_wait(loader) ?:
	      s3706_flash_write(loader, FLASH_CONFIG_PARTITION,
				image->flash_config, image->flash_config_size);
	if (ret)
		return ret;

	/* The boot loader reads the new partition table when it starts. */
	s3706_reset(loader->ts);
	return s3706_enter_bootloader(loader) ?:
	       s3706_flash_write(loader, CORE_CONFIG_PARTITION,
				 image->config, image->config_size) ?:
	       s3706_flash_write(loader, CORE_CODE_PARTITION, image->code, image->code_size);
}

int s3706_flash(struct s3706 *ts, const struct firmware *fw, bool force)
{
	struct s3706_loader loader = { .ts = ts };
	u8 status, build[3], config[CONFIG_ID_SIZE];
	struct s3706_image image = {};
	int ret, tries;

	ret = s3706_parse_image(fw, &image) ?:
	      s3706_select_page(ts, 0) ?:
	      s3706_flash_scan(&loader) ?:
	      s3706_read(ts, loader.data + V7_FLASH_STATUS_OFFSET, &status, 1);
	if (ret)
		return ret;

	if (!force && !(status & S3706_IN_BOOTLOADER)) {
		ret = s3706_read(ts, loader.f01_query + S3706_F01_QUERY_BUILD_ID,
				 build, sizeof(build)) ?:
		      s3706_read(ts, loader.control, config, sizeof(config));
		if (ret)
			return ret;
		if (!memcmp(build, image.build, sizeof(build)) &&
		    !memcmp(config, image.config, sizeof(config)))
			return 0;
	}

	ret = s3706_flash_query(&loader);
	if (ret)
		return ret;
	if (image.code_size % loader.block_size || image.config_size % loader.block_size ||
	    image.flash_config_size % loader.block_size)
		return -EINVAL;
	if (!(status & S3706_IN_BOOTLOADER)) {
		ret = s3706_check_partitions(&loader, &image);
		if (ret)
			return ret;
	}

	/* A chip with an erased flash stays in the boot loader. */
	for (tries = 0; tries < 3; tries++) {
		ret = s3706_program(&loader, &image);
		s3706_reset(ts);
		if (!ret)
			return 1;
		dev_err(&ts->client->dev, "firmware update failed: %d\n", ret);
	}
	return ret;
}
