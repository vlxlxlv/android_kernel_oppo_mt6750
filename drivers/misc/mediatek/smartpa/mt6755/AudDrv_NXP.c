/*
 * NXP TFA9890 SmartPA I2C driver for OPPO A1601 (MT6750/MT6755)
 * Exposes /dev/i2c0_tfa9890 on I2C0 0x35 (write 0x6a / read 0x6b).
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/device.h>
#include <linux/slab.h>
#include <linux/fs.h>
#include <linux/mm.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/uaccess.h>
#include "AudDrv_NXP_ioctl.h"

#define NXPEXTSPK_I2C_DEVNAME "i2c_TFA98XX"
#define RW_BUFFER_LENGTH 256
#define I2C_MASTER_CLOCK 400

static struct i2c_client *new_client;
static void *TfaI2CDMABuf_va;
static dma_addr_t TfaI2CDMABuf_pa;
static DEFINE_MUTEX(nxp_i2c_lock);

static int nxp_i2c_master_send(struct i2c_client *client, const char *buf, int count)
{
	int ret;
	struct i2c_adapter *adap = client->adapter;
	struct i2c_msg msg;

	msg.timing = I2C_MASTER_CLOCK;
	if (count <= 8) {
		msg.addr = client->addr & I2C_MASK_FLAG;
		msg.flags = client->flags & I2C_M_TEN;
		msg.len = count;
		msg.buf = (char *)buf;
	} else {
		if (!TfaI2CDMABuf_va)
			return -ENOMEM;
		memcpy(TfaI2CDMABuf_va, buf, count);
		msg.addr = (client->addr & I2C_MASK_FLAG) | I2C_DMA_FLAG;
		msg.flags = client->flags & I2C_M_TEN;
		msg.len = count;
		msg.buf = (char *)(uintptr_t)TfaI2CDMABuf_pa;
	}
	msg.ext_flag = client->ext_flag;
	ret = i2c_transfer(adap, &msg, 1);
	return (ret == 1) ? count : ret;
}

static int nxp_i2c_master_recv(struct i2c_client *client, char *buf, int count)
{
	int ret;
	struct i2c_adapter *adap = client->adapter;
	struct i2c_msg msg;

	msg.timing = I2C_MASTER_CLOCK;
	msg.flags = (client->flags & I2C_M_TEN) | I2C_M_RD;
	msg.len = count;
	msg.ext_flag = client->ext_flag;

	if (count <= 8) {
		msg.addr = client->addr & I2C_MASK_FLAG;
		msg.buf = buf;
		ret = i2c_transfer(adap, &msg, 1);
	} else {
		if (!TfaI2CDMABuf_va)
			return -ENOMEM;
		msg.addr = (client->addr & I2C_MASK_FLAG) | I2C_DMA_FLAG;
		msg.buf = (char *)(uintptr_t)TfaI2CDMABuf_pa;
		ret = i2c_transfer(adap, &msg, 1);
		if (ret == 1)
			memcpy(buf, TfaI2CDMABuf_va, count);
	}
	return (ret == 1) ? count : ret;
}

static int AudDrv_nxpspk_open(struct inode *inode, struct file *fp)
{
	return 0;
}

static ssize_t AudDrv_nxpspk_write(struct file *fp, const char __user *data,
				   size_t count, loff_t *offset)
{
	char kbuf[RW_BUFFER_LENGTH];
	int ret;

	if (!new_client)
		return -ENODEV;
	if (count > RW_BUFFER_LENGTH)
		count = RW_BUFFER_LENGTH;
	if (copy_from_user(kbuf, data, count))
		return -EFAULT;

	mutex_lock(&nxp_i2c_lock);
	ret = nxp_i2c_master_send(new_client, kbuf, count);
	mutex_unlock(&nxp_i2c_lock);
	return ret;
}

static ssize_t AudDrv_nxpspk_read(struct file *fp, char __user *data,
				  size_t count, loff_t *offset)
{
	char kbuf[RW_BUFFER_LENGTH];
	int ret;

	if (!new_client)
		return -ENODEV;
	if (count > RW_BUFFER_LENGTH)
		count = RW_BUFFER_LENGTH;

	mutex_lock(&nxp_i2c_lock);
	ret = nxp_i2c_master_recv(new_client, kbuf, count);
	mutex_unlock(&nxp_i2c_lock);
	if (ret < 0)
		return ret;
	if (copy_to_user(data, kbuf, ret))
		return -EFAULT;
	return ret;
}

static long AudDrv_nxpspk_ioctl(struct file *fp, unsigned int cmd, unsigned long arg)
{
	switch (cmd) {
	case I2C_SLAVE:
	case I2C_SLAVE_FORCE:
		if (new_client)
			new_client->addr = (unsigned short)arg;
		return 0;
	default:
		return 0;
	}
}

static const struct file_operations AudDrv_nxpspk_fops = {
	.owner = THIS_MODULE,
	.open = AudDrv_nxpspk_open,
	.read = AudDrv_nxpspk_read,
	.write = AudDrv_nxpspk_write,
	.unlocked_ioctl = AudDrv_nxpspk_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = AudDrv_nxpspk_ioctl,
#endif
};

static struct miscdevice AudDrv_nxpspk_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "i2c0_tfa9890",
	.fops = &AudDrv_nxpspk_fops,
};

static int NXPExtSpk_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	int ret;
	int rst_gpio;

	pr_info("tfa9890: probe addr=0x%02x\n", client->addr);
	new_client = client;

	rst_gpio = of_get_named_gpio(client->dev.of_node, "rst-gpio", 0);
	if (gpio_is_valid(rst_gpio)) {
		if (!gpio_request(rst_gpio, "tfa9890_rst")) {
			gpio_direction_output(rst_gpio, 0);
			msleep(2);
			gpio_set_value(rst_gpio, 1);
			msleep(2);
			gpio_set_value(rst_gpio, 0);
		}
	}

	client->dev.coherent_dma_mask = DMA_BIT_MASK(32);
	TfaI2CDMABuf_va = dma_alloc_coherent(&client->dev, 4096, &TfaI2CDMABuf_pa, GFP_KERNEL);
	if (!TfaI2CDMABuf_va)
		pr_err("tfa9890: dma_alloc_coherent failed\n");

	ret = misc_register(&AudDrv_nxpspk_device);
	if (ret) {
		pr_err("tfa9890: misc_register failed (%d)\n", ret);
		return ret;
	}
	pr_info("tfa9890: /dev/i2c0_tfa9890 registered successfully\n");
	return 0;
}

static int NXPExtSpk_i2c_remove(struct i2c_client *client)
{
	misc_deregister(&AudDrv_nxpspk_device);
	if (TfaI2CDMABuf_va) {
		dma_free_coherent(&client->dev, 4096, TfaI2CDMABuf_va, TfaI2CDMABuf_pa);
		TfaI2CDMABuf_va = NULL;
	}
	new_client = NULL;
	return 0;
}

static const struct i2c_device_id nxpExt_i2c_id[] = {
	{ NXPEXTSPK_I2C_DEVNAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, nxpExt_i2c_id);

static const struct of_device_id nxpExt_of_match[] = {
	{ .compatible = "mediatek,tfa9890" },
	{ .compatible = "mediatek,mtksmartpa" },
	{ }
};
MODULE_DEVICE_TABLE(of, nxpExt_of_match);

static struct i2c_driver NXPExtSpk_i2c_driver = {
	.driver = {
		.name = NXPEXTSPK_I2C_DEVNAME,
		.owner = THIS_MODULE,
		.of_match_table = nxpExt_of_match,
	},
	.probe = NXPExtSpk_i2c_probe,
	.remove = NXPExtSpk_i2c_remove,
	.id_table = nxpExt_i2c_id,
};

module_i2c_driver(NXPExtSpk_i2c_driver);

MODULE_DESCRIPTION("NXP TFA9890 SmartPA I2C driver for OPPO A1601");
MODULE_LICENSE("GPL");
