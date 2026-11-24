// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2023-2025, Qualcomm Innovation Center, Inc. All rights reserved.
 */
#define pr_fmt(fmt)	"UCSI: %s: " fmt, __func__

#include <clocksource/arm_arch_timer.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/ipc_logging.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qti_pmic_glink.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/machine.h>
#include <linux/usb/lenovo_ucsi.h>
#include <linux/delay.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_mux.h>
#include <linux/usb/role.h>

#include "drivers/usb/typec/ucsi/ucsi.h"

/* The status word read from the wire keeps the pre-6.18 layout. */
#define QTI_CONSTAT_PWR_OPMODE(_f_)	((_f_) & GENMASK(2, 0))
#define QTI_CONSTAT_PARTNER_FLAGS(_f_)	(((_f_) & GENMASK(12, 5)) >> 5)
#define QTI_CONSTAT_PARTNER_FLAG_USB	1
#define QTI_CONSTAT_PARTNER_TYPE(_f_)	(((_f_) & GENMASK(15, 13)) >> 13)

/* PPM specific definitions */
#define MSG_OWNER_UC			32779
#define MSG_TYPE_REQ_RESP		1
#define UCSI_V1_BUF_SIZE		48
/*
 * For UCSI v2.0, MSG_IN and MSG_OUT size got increased from 16 to 256 bytes
 * thereby increasing the total buffer size to 528 bytes.
 */
#define UCSI_V2_BUF_SIZE		528
#define UCSI_BUF_SIZE			UCSI_V2_BUF_SIZE

#define UC_NOTIFY_RECEIVER_UCSI		0x0
#define UC_UCSI_READ_BUF_REQ		0x11
#define UC_UCSI_WRITE_BUF_REQ		0x12
#define UC_UCSI_USBC_NOTIFY_IND		0x13

/* Generic definitions */
#define CMD_PENDING			1
#define UCSI_LOG_BUF_SIZE		256
#define NUM_LOG_PAGES			10
#define UCSI_WAIT_TIME_MS		5000

#define ucsi_dbg(udev, fmt, ...) \
	do { \
		ipc_log_string(smp_load_acquire(&(udev)->ipc_log), fmt, ##__VA_ARGS__); \
		pr_debug(fmt, ##__VA_ARGS__); \
	} while (0)

/* Lenovo dual-port state consumed by the glue, repeater and audio switches. */
unsigned int cc_port_num;
unsigned int cc_port_num_1;
unsigned int cc_port_num_2;
int C1_d_present;
int C2_d_present;
int con_now;
bool ext_fan_connected;
static int C1_analog_audio_present, C2_analog_audio_present;
EXPORT_SYMBOL(cc_port_num);
EXPORT_SYMBOL(C1_d_present);
EXPORT_SYMBOL(C2_d_present);
EXPORT_SYMBOL(con_now);
EXPORT_SYMBOL(ext_fan_connected);

enum partner_connect_type {
	CONNECT_OTG_DEVICE,
	CONNECT_PC_DEVICE,
	CONNECT_USB_HUB_DEVICE,
	CONNECT_DP_DEVICE,
	CONNECT_AC_ADAPTER,
	CONNECT_ANALOG_AUDIO,
	CONNECT_C2_PD_DEVICE,
	CONNECT_UNKNOWN_DEVICE,
	CONNECT_DEVICE_NULL,
	CONNECT_DEVICE_NOT_CHANGE,
};

struct ucsi_read_buf_req_msg {
	struct pmic_glink_hdr	hdr;
};

struct ucsi_read_buf_resp_msg {
	struct pmic_glink_hdr	hdr;
	u8			buf[UCSI_BUF_SIZE];
	u32			ret_code;
};

struct ucsi_write_buf_req_msg {
	struct pmic_glink_hdr	hdr;
	u8			buf[UCSI_BUF_SIZE];
	u32			reserved;
};

struct ucsi_write_buf_resp_msg {
	struct pmic_glink_hdr	hdr;
	u32			ret_code;
};

struct ucsi_notify_ind_msg {
	struct pmic_glink_hdr	hdr;
	u32			notification;
	u32			receiver;
	u32			reserved;
};

/* Verified TB323FU extension to the QTI UCSI response buffer. */
struct ucsi_wire_protocol {
	u8 connector_offset;
	u8 change_offset;
	u8 flags_offset;
	bool analog_audio_switch;
};

static const struct ucsi_wire_protocol lenovo_dual_port_v1 = {
	.connector_offset = 16,
	.change_offset = 28,
	.flags_offset = 30,
	.analog_audio_switch = true,
};

static const struct ucsi_wire_protocol lenovo_dual_port_v2 = {
	.connector_offset = 16,
	.change_offset = 28,
	.flags_offset = 30,
};

struct ucsi_dev {
	struct device			*dev;
	struct ucsi			*ucsi;
	const struct ucsi_wire_protocol *protocol;
	struct pmic_glink_client	*client;
	struct dentry			*debugfs_dir;
	void				*ipc_log;
	struct completion		read_ack;
	struct completion		write_ack;
	struct completion		sync_write_ack;
	struct mutex			read_lock;
	struct mutex			write_lock;
	/*
	 * GLINK's client_lock or port_lock may nest state_lock. Neither
	 * state_lock nor port_lock is held across GLINK reply waits or work drains.
	 */
	struct mutex			state_lock;
	struct mutex			port_lock;
	struct ucsi_read_buf_resp_msg	rx_buf;
	struct ucsi_write_buf_req_msg	tx_buf;
	u16				ucsi_version;
	unsigned long			flags;
	atomic_t			rx_valid;
	struct delayed_work		state_work;
	bool				ports_ready;
	bool				probe_done;
	bool				restart_pending;
	bool				removing;
	atomic_t			state;
	bool				remoteproc_timestamp_en;
	struct gpio_desc		*switch_dpmd_gpio;
	struct gpio_desc		*analog_audio_gpio;
};

struct remoteproc_ts {
	u32	hh;
	u32	mm;
	u32	ss;
	u32	dec;
};

static char *offset_to_name(unsigned int offset)
{
	char *type;

	switch (offset) {
	case UCSI_VERSION:
		type = "VER:";
		break;
	case UCSI_CCI:
		type = "CCI:";
		break;
	case UCSI_CONTROL:
		type = "CONTROL:";
		break;
	case UCSI_MESSAGE_IN:
		type = "MSG_IN:";
		break;
	case UCSI_MESSAGE_OUT:
		type = "MSG_OUT:";
		break;
	default:
		type = "UNKNOWN:";
		break;
	}

	return type;
}

#define CLK_FREQ_KHZ		19200

static void get_remoteproc_timestamp(struct remoteproc_ts *ts)
{
	u64 us = (arch_timer_read_counter() * 1000 / CLK_FREQ_KHZ);
	u64 ss = div64_u64(us, 1000000);

	ts->dec = (u32)(us - (ss * 1000000llu));
	ts->hh = (u32)div64_u64(ss, 3600);
	ts->mm = (u32)(div64_u64(ss, 60) - (ts->hh * 60));
	ts->ss = (u32)(ss - (ts->hh * 3600 + ts->mm * 60));
}

static void ucsi_log(struct ucsi_dev *udev, const char *prefix,
			unsigned int offset, u8 *buf, size_t len)
{
	char str[UCSI_LOG_BUF_SIZE] = { 0 };
	u32 i, pos = 0;
	struct remoteproc_ts ts;

	for (i = 0; i < len && pos < sizeof(str) - 1; i++)
		pos += scnprintf(str + pos, sizeof(str) - pos, "%02x ", buf[i]);

	str[pos] = '\0';

	if (udev->remoteproc_timestamp_en) {
		get_remoteproc_timestamp(&ts);
		ucsi_dbg(udev, "%s %s %s (%02u:%02u:%02u.%06u)\n",
			prefix, offset_to_name(offset), str, ts.hh, ts.mm, ts.ss, ts.dec);
	} else {
		ucsi_dbg(udev, "%s %s %s\n", prefix, offset_to_name(offset), str);
	}
}

static size_t ucsi_get_max_len(struct ucsi_dev *udev, bool tx)
{
	size_t max_len = 0;

	if (!udev->ucsi_version || (udev->ucsi_version > UCSI_VERSION_1_2 &&
	    udev->ucsi_version <= UCSI_VERSION_2_1)) {
		/* If UCSI version is unknown, use the maximum length. */
		if (tx)
			max_len = sizeof(struct ucsi_write_buf_req_msg);
		else
			max_len = sizeof(struct ucsi_read_buf_resp_msg);
	} else if (udev->ucsi_version <= UCSI_VERSION_1_2) {
		/*
		 * This is basically following the size of struct
		 * ucsi_read_buf_resp_msg or ucsi_write_buf_req_msg
		 * but with appropriate UCSI message buffer size.
		 */
		max_len = sizeof(struct pmic_glink_hdr) + UCSI_V1_BUF_SIZE +
				sizeof(u32);
	}

	return max_len;
}

/*
 * The RX path sets the secondary port mode inline, so the mux sees modes in
 * the order the notifications arrived. port_lock keeps the connectors alive
 * meanwhile and is never held while waiting for a GLINK reply.
 */
static void ucsi_qti_set_port_mode(struct ucsi_dev *udev, int mode)
{
	mutex_lock(&udev->port_lock);
	if (udev->ports_ready && atomic_read(&udev->state) == PMIC_GLINK_STATE_UP &&
	    udev->ucsi->connector &&
	    udev->ucsi->cap.num_connectors >= 2)
		typec_set_mode(udev->ucsi->connector[1].port, mode);
	mutex_unlock(&udev->port_lock);
}

static int handle_ucsi_read_ack(struct ucsi_dev *udev, void *data, size_t len)
{
	size_t max_len;
	u8 *val = data;
	u8 connector, partner_type, power_mode;
	u16 change, flags;
	bool partner_usb;
	enum partner_connect_type dev_type;
	int gpio_value;

	max_len = ucsi_get_max_len(udev, false);
	if (len < 32 || len > max_len) {
		pr_err("Incorrect received length %zu expected %zu\n", len,
			max_len);
		atomic_set(&udev->rx_valid, 0);
		return -EINVAL;
	}

	if (udev->protocol) {
		/* TB323 wire offsets are unchanged for both supported UCSI versions. */
		connector = val[udev->protocol->connector_offset] / 2;
		change = val[udev->protocol->change_offset + 1] << 8 |
			val[udev->protocol->change_offset];
		flags = val[udev->protocol->flags_offset + 1] << 8 |
			val[udev->protocol->flags_offset];
		partner_type = QTI_CONSTAT_PARTNER_TYPE(flags);
		power_mode = QTI_CONSTAT_PWR_OPMODE(flags);
		partner_usb = !!(QTI_CONSTAT_PARTNER_FLAGS(flags) &
				 QTI_CONSTAT_PARTNER_FLAG_USB);
		if (connector == 1)
			C1_analog_audio_present = partner_type == UCSI_CONSTAT_PARTNER_TYPE_AUDIO;
		else if (connector == 2)
			C2_analog_audio_present = partner_type == UCSI_CONSTAT_PARTNER_TYPE_AUDIO;
		/* The board uses a separate analog-audio switch. */
		if (udev->protocol->analog_audio_switch)
			gpiod_set_value_cansleep(udev->analog_audio_gpio,
					       !!(C1_analog_audio_present |
						  C2_analog_audio_present));

		dev_type = CONNECT_DEVICE_NOT_CHANGE;
		if (connector && change && partner_usb) {
			if ((partner_type == UCSI_CONSTAT_PARTNER_TYPE_DFP ||
			     partner_type == UCSI_CONSTAT_PARTNER_TYPE_UFP) &&
			    (power_mode == UCSI_CONSTAT_PWR_OPMODE_TYPEC1_5 ||
			     power_mode == UCSI_CONSTAT_PWR_OPMODE_DEFAULT ||
			     power_mode == UCSI_CONSTAT_PWR_OPMODE_BC ||
			     power_mode == UCSI_CONSTAT_PWR_OPMODE_TYPEC3_0))
				dev_type = CONNECT_OTG_DEVICE;
			else if ((partner_type == UCSI_CONSTAT_PARTNER_TYPE_DFP &&
				  power_mode == UCSI_CONSTAT_PWR_OPMODE_PD) ||
				 (!partner_type && (power_mode == UCSI_CONSTAT_PWR_OPMODE_TYPEC1_5 ||
						    power_mode == UCSI_CONSTAT_PWR_OPMODE_DEFAULT)))
				dev_type = CONNECT_PC_DEVICE;
			else if (!partner_type && power_mode == UCSI_CONSTAT_PWR_OPMODE_TYPEC3_0)
				dev_type = CONNECT_AC_ADAPTER;
			else if (partner_type == UCSI_CONSTAT_PARTNER_TYPE_CABLE_AND_UFP &&
				 (power_mode & (BIT(0) | BIT(2))))
				dev_type = CONNECT_USB_HUB_DEVICE;
			else if (partner_type == UCSI_CONSTAT_PARTNER_TYPE_UFP &&
				 power_mode == UCSI_CONSTAT_PWR_OPMODE_PD)
				dev_type = connector == 2 && !C1_d_present ?
					CONNECT_C2_PD_DEVICE : CONNECT_DP_DEVICE;
			else if (partner_type == UCSI_CONSTAT_PARTNER_TYPE_AUDIO)
				dev_type = CONNECT_ANALOG_AUDIO;
			else
				dev_type = CONNECT_UNKNOWN_DEVICE;
		} else if (connector && change) {
			if (partner_type == UCSI_CONSTAT_PARTNER_TYPE_CABLE_AND_UFP &&
			    power_mode == UCSI_CONSTAT_PWR_OPMODE_PD)
				dev_type = CONNECT_DP_DEVICE;
			else if ((partner_type == UCSI_CONSTAT_PARTNER_TYPE_DFP ||
				  partner_type == UCSI_CONSTAT_PARTNER_TYPE_UFP) &&
				 power_mode == UCSI_CONSTAT_PWR_OPMODE_PD)
				dev_type = CONNECT_AC_ADAPTER;
			else if (partner_type == UCSI_CONSTAT_PARTNER_TYPE_AUDIO)
				dev_type = CONNECT_ANALOG_AUDIO;
			else
				dev_type = CONNECT_UNKNOWN_DEVICE;
		}
		if (connector && change && !flags)
			dev_type = CONNECT_DEVICE_NULL;

		switch (dev_type) {
		case CONNECT_OTG_DEVICE:
		case CONNECT_PC_DEVICE:
		case CONNECT_USB_HUB_DEVICE:
		case CONNECT_C2_PD_DEVICE:
			if (connector == 1)
				C1_d_present = 1;
			else if (connector == 2)
				C2_d_present = 1;
			break;
		case CONNECT_DP_DEVICE:
			if (connector == 1)
				C1_d_present = 0;
			break;
		case CONNECT_AC_ADAPTER:
		case CONNECT_ANALOG_AUDIO:
			if (connector == 1)
				C1_d_present = 0;
			else if (connector == 2)
				C2_d_present = 0;
			break;
		case CONNECT_DEVICE_NULL:
			if (connector == 1)
				C1_d_present = 0;
			else if (connector == 2)
				C2_d_present = 0;
			/* Stock skips the fan override for a disconnect response. */
			goto select_data_port;
		default:
			break;
		}
		if (ext_fan_connected)
			C1_d_present = 1;

	select_data_port:
		if (C1_d_present == 1 && C2_d_present == 0) {
			gpiod_set_value_cansleep(udev->switch_dpmd_gpio, 0);
			usleep_range(10000, 11000);
		} else if (C1_d_present == 0 && C2_d_present == 1) {
			gpiod_set_value_cansleep(udev->switch_dpmd_gpio, 1);
			usleep_range(10000, 11000);
		} else if (C1_d_present == 1 && C2_d_present == 1) {
			gpiod_set_value_cansleep(udev->switch_dpmd_gpio, 0);
			usleep_range(10000, 11000);
		}
		gpio_value = gpiod_get_value_cansleep(udev->switch_dpmd_gpio);
		cc_port_num_2 = connector;
		cc_port_num = cc_port_num_1 | cc_port_num_2;
		if (connector == 2 && partner_type == UCSI_CONSTAT_PARTNER_TYPE_AUDIO)
			ucsi_qti_set_port_mode(udev, TYPEC_MODE_AUDIO);
		else if (connector == 2 && change && !flags)
			ucsi_qti_set_port_mode(udev, TYPEC_STATE_SAFE);
		if (val[udev->protocol->connector_offset] >= 2)
			pr_info("[LENOVO_UCSI] port_num = %d, change = 0x%04X, flag = 0x%04X, partner_type = %d, usb = %d, opmode = %d, dev_type = %d, c1_data = %d, c2_data = %d, gpio = %d\n",
				connector, change, flags, partner_type, partner_usb,
				power_mode, dev_type, C1_d_present, C2_d_present,
				gpio_value);
	}

	memset(&udev->rx_buf, 0, sizeof(udev->rx_buf));
	memcpy(&udev->rx_buf, data, len);
	if (udev->rx_buf.ret_code) {
		pr_err("ret_code: %u\n", udev->rx_buf.ret_code);
		return -EINVAL;
	}

	pr_debug("read ack\n");
	atomic_set(&udev->rx_valid, 1);
	complete(&udev->read_ack);

	return 0;
}

static int handle_ucsi_write_ack(struct ucsi_dev *udev, void *data, size_t len)
{
	struct ucsi_write_buf_resp_msg *msg_ptr;

	if (len != sizeof(*msg_ptr)) {
		pr_err("Incorrect received length %zu expected %zu\n", len,
			sizeof(*msg_ptr));
		return -EINVAL;
	}

	msg_ptr = data;
	if (msg_ptr->ret_code) {
		pr_err("ret_code: %u\n", msg_ptr->ret_code);
		return -EINVAL;
	}

	pr_debug("write ack\n");
	complete(&udev->write_ack);

	return 0;
}

static int handle_ucsi_notify(struct ucsi_dev *udev, void *data, size_t len)
{
	struct ucsi_notify_ind_msg *msg_ptr;
	struct ucsi_connector *con;
	u32 cci;
	u8 con_num;

	if (len != sizeof(*msg_ptr)) {
		pr_err("Incorrect received length %zu expected %zu\n", len,
			sizeof(*msg_ptr));
		return -EINVAL;
	}

	mutex_lock(&udev->port_lock);
	if (atomic_read(&udev->state) == PMIC_GLINK_STATE_DOWN) {
		pr_err("glink state is down\n");
		mutex_unlock(&udev->port_lock);
		return -ENOTCONN;
	}

	if (!udev->ucsi) {
		pr_err("ucsi is NULL\n");
		mutex_unlock(&udev->port_lock);
		return -ENODEV;
	}

	msg_ptr = data;
	cci = msg_ptr->notification;
	ucsi_log(udev, "notify:", UCSI_CCI, (u8 *)&cci, sizeof(cci));

	/* In-flight commands can still complete after the port gate closes. */
	if (test_bit(CMD_PENDING, &udev->flags) &&
		cci & (UCSI_CCI_ACK_COMPLETE | UCSI_CCI_COMMAND_COMPLETE)) {
		pr_debug("received ack\n");
		complete(&udev->sync_write_ack);
	}

	con_num = UCSI_CCI_CONNECTOR(cci);
	if (udev->protocol) {
		cc_port_num_1 = con_num;
		cc_port_num = cc_port_num_1 | cc_port_num_2;
	}
	if (!udev->ports_ready)
		goto unlock;

	pr_debug("con_num: %u num_connectors: %u\n", con_num,
		udev->ucsi->cap.num_connectors);

	if (con_num && con_num <= udev->ucsi->cap.num_connectors &&
		udev->ucsi->connector) {
		con = &udev->ucsi->connector[con_num - 1];
		if (con && con->ucsi)
			ucsi_connector_change(udev->ucsi, con_num);
	}
unlock:
	mutex_unlock(&udev->port_lock);

	return 0;
}

static int ucsi_callback(void *priv, void *data, size_t len)
{
	struct pmic_glink_hdr *hdr = data;
	struct ucsi_dev *udev = priv;
	struct remoteproc_ts ts;

	if (udev->remoteproc_timestamp_en) {
		get_remoteproc_timestamp(&ts);
		ucsi_dbg(udev, "owner: %u type: %u opcode: %u len:%zu (%02u:%02u:%02u.%06u)\n",
			hdr->owner, hdr->type, hdr->opcode, len, ts.hh, ts.mm,
			ts.ss, ts.dec);
	} else {
		ucsi_dbg(udev, "owner: %u type: %u opcode: %u len:%zu\n", hdr->owner,
			hdr->type, hdr->opcode, len);
	}

	if (hdr->opcode == UC_UCSI_READ_BUF_REQ)
		handle_ucsi_read_ack(udev, data, len);
	else if (hdr->opcode == UC_UCSI_WRITE_BUF_REQ)
		handle_ucsi_write_ack(udev, data, len);
	else if (hdr->opcode == UC_UCSI_USBC_NOTIFY_IND)
		handle_ucsi_notify(udev, data, len);
	else
		pr_err("Unknown message opcode: %d\n", hdr->opcode);

	return 0;
}

static bool validate_ucsi_msg(struct ucsi_dev *udev, unsigned int offset,
				size_t len)
{
	size_t max_len = 0;

	if (udev->ucsi_version <= UCSI_VERSION_1_2)
		max_len = UCSI_V1_BUF_SIZE;
	else if (udev->ucsi_version <= UCSI_VERSION_2_1)
		max_len = UCSI_V2_BUF_SIZE;

	pr_debug("offset %u len %zu max_len: %zu\n", offset, len, max_len);

	if (offset + len > max_len) {
		pr_err("Incorrect length %zu or offset %u\n", len, offset);
		return false;
	}

	return true;
}

static int ucsi_qti_glink_write(struct ucsi_dev *udev, unsigned int offset,
			       const void *val, size_t val_len, bool sync)
{
	struct ucsi_write_buf_req_msg *ucsi_buf;
	size_t tx_len;
	int rc;

	if (!validate_ucsi_msg(udev, offset, val_len))
		return -EINVAL;

	ucsi_log(udev, sync ? "sync_write:" : "async_write:", offset,
			(u8 *)val, val_len);

	if (atomic_read(&udev->state) == PMIC_GLINK_STATE_DOWN)
		return 0;

	mutex_lock(&udev->write_lock);
	ucsi_buf = &udev->tx_buf;
	memset(ucsi_buf, 0, sizeof(*ucsi_buf));
	ucsi_buf->hdr.owner = MSG_OWNER_UC;
	ucsi_buf->hdr.type = MSG_TYPE_REQ_RESP;
	ucsi_buf->hdr.opcode = UC_UCSI_WRITE_BUF_REQ;
	memcpy(&ucsi_buf->buf[offset], val, val_len);
	tx_len = ucsi_get_max_len(udev, true);

	pr_debug("%s write\n", sync ? "sync" : "async");
	reinit_completion(&udev->write_ack);

	if (sync) {
		set_bit(CMD_PENDING, &udev->flags);
		reinit_completion(&udev->sync_write_ack);
	}

	rc = pmic_glink_write(udev->client, ucsi_buf, tx_len);
	if (rc < 0) {
		pr_err("Error in sending message rc=%d\n", rc);
		goto out;
	}

	rc = wait_for_completion_timeout(&udev->write_ack,
				msecs_to_jiffies(UCSI_WAIT_TIME_MS));
	if (!rc) {
		pr_err("timed out\n");
		rc = -ETIMEDOUT;
		goto out;
	} else {
		rc = 0;
	}

	if (sync) {
		rc = wait_for_completion_timeout(&udev->sync_write_ack,
					msecs_to_jiffies(UCSI_WAIT_TIME_MS));
		if (!rc) {
			pr_err("timed out for sync_write_ack\n");
			rc = -ETIMEDOUT;
			goto out;
		} else {
			rc = 0;
		}
	}

out:
	if (sync)
		clear_bit(CMD_PENDING, &udev->flags);

	mutex_unlock(&udev->write_lock);
	return rc;
}

static int ucsi_qti_async_control(struct ucsi *ucsi, u64 command)
{
	struct ucsi_dev *udev = ucsi_get_drvdata(ucsi);

	return ucsi_qti_glink_write(udev, UCSI_CONTROL, &command,
				sizeof(command), false);
}


static int ucsi_qti_read_cci(struct ucsi *ucsi, u32 *cci);
static int ucsi_qti_read_message_in(struct ucsi *ucsi, void *val,
				    size_t val_len);

static int ucsi_qti_sync_control(struct ucsi *ucsi, u64 command, u32 *cci,
				 void *data, size_t size)
{
	struct ucsi_dev *udev = ucsi_get_drvdata(ucsi);
	int ret;

	ret = ucsi_qti_glink_write(udev, UCSI_CONTROL, &command,
				   sizeof(command), true);

	if (!ret && cci)
		ret = ucsi_qti_read_cci(ucsi, cci);

	if (!ret && data && (*cci & UCSI_CCI_COMMAND_COMPLETE))
		ret = ucsi_qti_read_message_in(ucsi, data, size);

	return ret;
}

static int ucsi_qti_read(struct ucsi_dev *udev, unsigned int offset,
			       void *val, size_t val_len)
{
	struct ucsi_read_buf_req_msg ucsi_buf = { { 0 } };
	int rc;

	if (!validate_ucsi_msg(udev, offset, val_len))
		return -EINVAL;

	if (atomic_read(&udev->state) == PMIC_GLINK_STATE_DOWN)
		return 0;

	ucsi_buf.hdr.owner = MSG_OWNER_UC;
	ucsi_buf.hdr.type = MSG_TYPE_REQ_RESP;
	ucsi_buf.hdr.opcode = UC_UCSI_READ_BUF_REQ;

	mutex_lock(&udev->read_lock);

	pr_debug("read offset %s len %zu\n", offset_to_name(offset), val_len);
	reinit_completion(&udev->read_ack);
	rc = pmic_glink_write(udev->client, &ucsi_buf,
					sizeof(ucsi_buf));
	if (rc < 0) {
		pr_err("Error in sending message rc=%d\n", rc);
		goto out;
	}

	rc = wait_for_completion_timeout(&udev->read_ack,
				msecs_to_jiffies(UCSI_WAIT_TIME_MS));
	if (!rc) {
		pr_err("timed out\n");
		rc = -ETIMEDOUT;
		goto out;
	} else {
		rc = 0;
	}

	if (!atomic_read(&udev->rx_valid)) {
		rc = -ENODATA;
		goto out;
	}

	memcpy((u8 *)val, &udev->rx_buf.buf[offset], val_len);
	atomic_set(&udev->rx_valid, 0);
	ucsi_log(udev, "read:", offset, (u8 *)val, val_len);
	if (udev->protocol && val_len == 4 && ((u8 *)val)[0])
		con_now = ((u8 *)val)[0] / 2;

out:
	mutex_unlock(&udev->read_lock);

	return rc;
}

static int ucsi_qti_read_version(struct ucsi *ucsi, u16 *version)
{
	struct ucsi_dev *udev = ucsi_get_drvdata(ucsi);

	return ucsi_qti_read(udev, UCSI_VERSION, version, sizeof(*version));
}

static int ucsi_qti_read_cci(struct ucsi *ucsi, u32 *cci)
{
	struct ucsi_dev *udev = ucsi_get_drvdata(ucsi);

	return ucsi_qti_read(udev, UCSI_CCI, cci, sizeof(*cci));
}

static int ucsi_qti_read_message_in(struct ucsi *ucsi, void *val,
					size_t val_len)
{
	struct ucsi_dev *udev = ucsi_get_drvdata(ucsi);

	return ucsi_qti_read(udev, UCSI_MESSAGE_IN, val, val_len);
}

static const struct ucsi_operations ucsi_qti_ops = {
	.read_version = ucsi_qti_read_version,
	.read_cci = ucsi_qti_read_cci,
	.poll_cci = ucsi_qti_read_cci,
	.read_message_in = ucsi_qti_read_message_in,
	.sync_control = ucsi_qti_sync_control,
	.async_control = ucsi_qti_async_control,
};

/* Audio imports UCSI state through FSA, so module ordering cannot break
 * this supplier cycle. Keep the GLINK client bound while the actual role and
 * sound-node mux providers register, before starting the core's bounded init.
 */
static int ucsi_dual_port_suppliers_ready(struct ucsi_dev *udev)
{
	struct fwnode_handle *child;
	struct usb_role_switch *role;
	struct typec_mux *mux;
	int ret;

	if (udev->protocol != &lenovo_dual_port_v2)
		return 0;

	device_for_each_child_node(udev->dev, child) {
		role = fwnode_usb_role_switch_get(child);
		if (IS_ERR(role)) {
			ret = PTR_ERR(role);
			fwnode_handle_put(child);
			return ret;
		}
		usb_role_switch_put(role);
		mux = fwnode_typec_mux_get(child);
		if (IS_ERR(mux)) {
			ret = PTR_ERR(mux);
			fwnode_handle_put(child);
			return ret;
		}
		typec_mux_put(mux);
	}
	return 0;
}

/* Probe owns setup until it enables state_work. */
static int ucsi_setup(struct ucsi_dev *udev, bool *supplier_deferred)
{
	struct ucsi *ucsi;
	int rc;

	rc = ucsi_dual_port_suppliers_ready(udev);
	*supplier_deferred = rc == -EPROBE_DEFER;
	if (*supplier_deferred)
		return 0;
	if (rc)
		return rc;

	if (udev->ucsi) {
		dev_err(udev->dev, "ucsi is not NULL\n");
		return -EINVAL;
	}

	if (udev->protocol == &lenovo_dual_port_v2 &&
	    atomic_read(&udev->state) == PMIC_GLINK_STATE_DOWN)
		return -ENOTCONN;

	ucsi = ucsi_create(udev->dev, &ucsi_qti_ops);
	if (IS_ERR(ucsi)) {
		rc = PTR_ERR(ucsi);
		dev_err(udev->dev, "ucsi_create failed rc=%d\n", rc);
		return rc;
	}

	ucsi_set_drvdata(ucsi, udev);
	mutex_lock(&udev->port_lock);
	udev->ucsi = ucsi;
	mutex_unlock(&udev->port_lock);

	rc = ucsi_register(ucsi);
	if (rc) {
		dev_err(udev->dev, "ucsi_register failed rc=%d\n", rc);
		mutex_lock(&udev->port_lock);
		udev->ucsi = NULL;
		mutex_unlock(&udev->port_lock);
		ucsi_destroy(ucsi);
		return rc;
	}

	mutex_lock(&udev->port_lock);
	mutex_lock(&udev->state_lock);
	udev->ports_ready = !udev->removing;
	mutex_unlock(&udev->state_lock);
	mutex_unlock(&udev->port_lock);
	return 0;
}

static void ucsi_qti_unregister(struct ucsi_dev *udev)
{
	struct ucsi *ucsi;

	mutex_lock(&udev->port_lock);
	ucsi = udev->ucsi;
	udev->ports_ready = false;
	mutex_unlock(&udev->port_lock);

	if (!ucsi)
		return;

	/* Keep command completions available while the core drains its work. */
	ucsi_unregister(ucsi);
	mutex_lock(&udev->port_lock);
	udev->ucsi = NULL;
	mutex_unlock(&udev->port_lock);
	ucsi_destroy(ucsi);
}

static void ucsi_qti_state_work(struct work_struct *work)
{
	struct ucsi_dev *udev = container_of(to_delayed_work(work),
					   struct ucsi_dev, state_work);
	enum pmic_glink_state state;
	bool supplier_deferred;
	bool restart;

	mutex_lock(&udev->state_lock);
	if (udev->removing) {
		mutex_unlock(&udev->state_lock);
		return;
	}
	state = atomic_read(&udev->state);
	/* A DOWN that UP followed before this run still restarted the PPM. */
	restart = udev->restart_pending;
	udev->restart_pending = false;
	mutex_unlock(&udev->state_lock);

	if (state == PMIC_GLINK_STATE_DOWN || restart) {
		if (udev->ucsi)
			ucsi_qti_unregister(udev);
		else
			dev_dbg(udev->dev, "ucsi is NULL\n");
		if (state == PMIC_GLINK_STATE_DOWN)
			return;
	}

	ucsi_setup(udev, &supplier_deferred);
	if (!supplier_deferred)
		return;

	/* A supplier retry must leave any immediate state work queued. */
	mutex_lock(&udev->state_lock);
	if (!udev->removing && atomic_read(&udev->state) == PMIC_GLINK_STATE_UP)
		queue_delayed_work(system_long_wq, &udev->state_work,
				   msecs_to_jiffies(1000));
	mutex_unlock(&udev->state_lock);
}

static void ucsi_qti_state_cb(void *priv, enum pmic_glink_state state)
{
	struct ucsi_dev *udev = priv;

	dev_dbg(udev->dev, "state: %d\n", state);

	/* GLINK holds client_lock, which RX needs to deliver replies. */
	mutex_lock(&udev->state_lock);
	if (!udev->removing) {
		atomic_set(&udev->state, state);
		if (state == PMIC_GLINK_STATE_DOWN)
			udev->restart_pending = true;
		if (udev->probe_done)
			mod_delayed_work(system_long_wq, &udev->state_work, 0);
	}
	mutex_unlock(&udev->state_lock);
}

static void ucsi_qti_release_audio_gpio(void *data)
{
	gpiochip_free_own_desc(data);
}

static int ucsi_qti_init_gpios(struct device *dev, struct ucsi_dev *udev)
{
	struct of_phandle_args args;
	struct gpio_device *gdev;
	int rc;

	udev->switch_dpmd_gpio = devm_gpiod_get_index(dev, NULL, 0, GPIOD_OUT_LOW);
	if (IS_ERR(udev->switch_dpmd_gpio))
		return PTR_ERR(udev->switch_dpmd_gpio);
	if (!udev->protocol->analog_audio_switch)
		return 0;

	rc = of_parse_phandle_with_args(dev->of_node,
			"lenovo,analog-audio-switch-gpios", "#gpio-cells", 0, &args);
	if (rc)
		return rc;
	gdev = gpio_device_find_by_fwnode(of_fwnode_handle(args.np));
	of_node_put(args.np);
	if (!gdev)
		return -EPROBE_DEFER;
	udev->analog_audio_gpio = gpiochip_request_own_desc(gpio_device_get_chip(gdev),
							args.args[0], "lenovo-analog-audio", args.args[1],
							GPIOD_OUT_LOW);
	gpio_device_put(gdev);
	if (IS_ERR(udev->analog_audio_gpio))
		return PTR_ERR(udev->analog_audio_gpio);
	return devm_add_action_or_reset(dev, ucsi_qti_release_audio_gpio,
				      udev->analog_audio_gpio);
}

static void ucsi_qti_teardown(struct ucsi_dev *udev, bool glink_down)
{
	mutex_lock(&udev->port_lock);
	mutex_lock(&udev->state_lock);
	udev->removing = true;
	udev->ports_ready = false;
	if (glink_down)
		atomic_set(&udev->state, PMIC_GLINK_STATE_DOWN);
	mutex_unlock(&udev->state_lock);
	mutex_unlock(&udev->port_lock);

	cancel_delayed_work_sync(&udev->state_work);
	ucsi_qti_unregister(udev);
}

static int ucsi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pmic_glink_client_data client_data;
	struct ucsi_dev *udev;
	bool supplier_deferred;
	void *ipc_log;
	u16 version = 0;
	int rc;

	udev = devm_kzalloc(dev, sizeof(*udev), GFP_KERNEL);
	if (!udev)
		return -ENOMEM;

	udev->dev = dev;
	udev->protocol = device_get_match_data(dev);
	if (udev->protocol) {
		rc = ucsi_qti_init_gpios(dev, udev);
		if (rc)
			return dev_err_probe(dev, rc, "dual-port GPIO setup failed\n");
	}

	INIT_DELAYED_WORK(&udev->state_work, ucsi_qti_state_work);
	mutex_init(&udev->port_lock);
	mutex_init(&udev->read_lock);
	mutex_init(&udev->write_lock);
	mutex_init(&udev->state_lock);
	init_completion(&udev->read_ack);
	init_completion(&udev->write_ack);
	init_completion(&udev->sync_write_ack);
	atomic_set(&udev->rx_valid, 0);
	atomic_set(&udev->state, PMIC_GLINK_STATE_UP);

	client_data.id = MSG_OWNER_UC;
	client_data.name = "ucsi";
	client_data.msg_cb = ucsi_callback;
	client_data.priv = udev;
	client_data.state_cb = ucsi_qti_state_cb;

	udev->client = pmic_glink_register_client(dev, &client_data);
	if (IS_ERR(udev->client)) {
		rc = PTR_ERR(udev->client);
		if (rc != -EPROBE_DEFER)
			dev_err(dev, "Error in registering with pmic_glink rc=%d\n",
				rc);
		return rc;
	}

	rc = ucsi_qti_read(udev, UCSI_VERSION, &version, sizeof(version));
	if (rc < 0)  {
		dev_err(dev, "Error reading version rc=%d\n", rc);
		ucsi_qti_teardown(udev, false);
		pmic_glink_unregister_client(udev->client);
		return rc;
	}

	if (version == 0 || version > UCSI_VERSION_2_1) {
		dev_err(dev, "UCSI version %x not supported\n", version);
		ucsi_qti_teardown(udev, false);
		pmic_glink_unregister_client(udev->client);
		return -ENODEV;
	}

	dev_info(dev, "UCSI version: %x\n", version);
	udev->ucsi_version = version;

	platform_set_drvdata(pdev, udev);

	ipc_log = ipc_log_context_create(NUM_LOG_PAGES, "ucsi", 0);
	smp_store_release(&udev->ipc_log, ipc_log);
	if (!ipc_log)
		dev_warn(dev, "Error in creating ipc_log_context\n");

	udev->debugfs_dir = debugfs_create_dir("ucsi_glink", NULL);
	if (IS_ERR(udev->debugfs_dir)) {
		dev_err(dev, "Failed to create ucsi_glink directory: %ld\n",
			PTR_ERR(udev->debugfs_dir));
		udev->debugfs_dir = NULL;
	} else {
		debugfs_create_bool("remoteproc_timestamp_en", 0600,
				udev->debugfs_dir,
				&udev->remoteproc_timestamp_en);
	}

	rc = ucsi_setup(udev, &supplier_deferred);
	if (rc) {
		debugfs_remove_recursive(udev->debugfs_dir);
		ucsi_qti_teardown(udev, false);
		pmic_glink_unregister_client(udev->client);
		ipc_log_context_destroy(udev->ipc_log);
		return rc;
	}

	mutex_lock(&udev->state_lock);
	udev->probe_done = true;
	if (atomic_read(&udev->state) == PMIC_GLINK_STATE_DOWN ||
	    udev->restart_pending)
		queue_delayed_work(system_long_wq, &udev->state_work, 0);
	else if (supplier_deferred)
		queue_delayed_work(system_long_wq, &udev->state_work,
				   msecs_to_jiffies(1000));
	mutex_unlock(&udev->state_lock);

	return 0;
}

static void ucsi_remove(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ucsi_dev *udev = dev_get_drvdata(dev);
	int rc;

	debugfs_remove_recursive(udev->debugfs_dir);
	/* The GLINK client stays registered until the UCSI teardown is done. */
	ucsi_qti_teardown(udev, udev->protocol == &lenovo_dual_port_v2);

	rc = pmic_glink_unregister_client(udev->client);
	if (rc < 0)
		dev_err(dev, "pmic_glink_unregister_client failed rc=%d\n",
			rc);

	ipc_log_context_destroy(udev->ipc_log);
}

static const struct of_device_id ucsi_match_table[] = {
	{ .compatible = "lenovo,dual-port-ucsi-glink-v2", .data = &lenovo_dual_port_v2 },
	{ .compatible = "lenovo,dual-port-ucsi-glink-v1", .data = &lenovo_dual_port_v1 },
	{.compatible = "qcom,ucsi-glink"},
	{},
};

static struct platform_driver ucsi_driver = {
	.driver	= {
		.name = "ucsi_glink",
		.of_match_table = ucsi_match_table,
	},
	.probe	= ucsi_probe,
	.remove	= ucsi_remove,
};

module_platform_driver(ucsi_driver);

MODULE_DESCRIPTION("QTI UCSI Glink driver");
MODULE_LICENSE("GPL");
