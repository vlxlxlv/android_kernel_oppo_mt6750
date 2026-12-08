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
#define RW_BUFFER_LENGTH 8192
#define I2C_MASTER_CLOCK 400

static struct i2c_client *new_client;
static char *g_rw_buf;
static DEFINE_MUTEX(nxp_i2c_lock);

static int AudDrv_nxpspk_open(struct inode *inode, struct file *fp)
{
	return 0;
}

static ssize_t AudDrv_nxpspk_write(struct file *fp, const char __user *data,
				   size_t count, loff_t *offset)
{
	int ret;

	if (!new_client || !g_rw_buf)
		return -ENODEV;
	if (count > RW_BUFFER_LENGTH)
		count = RW_BUFFER_LENGTH;

	mutex_lock(&nxp_i2c_lock);
	if (copy_from_user(g_rw_buf, data, count)) {
		mutex_unlock(&nxp_i2c_lock);
		return -EFAULT;
	}
	new_client->timing = I2C_MASTER_CLOCK;
	ret = i2c_master_send(new_client, g_rw_buf, count);
	mutex_unlock(&nxp_i2c_lock);
	return ret;
}

static ssize_t AudDrv_nxpspk_read(struct file *fp, char __user *data,
				  size_t count, loff_t *offset)
{
	int ret;

	if (!new_client || !g_rw_buf)
		return -ENODEV;
	if (count > RW_BUFFER_LENGTH)
		count = RW_BUFFER_LENGTH;

	mutex_lock(&nxp_i2c_lock);
	new_client->timing = I2C_MASTER_CLOCK;
	ret = i2c_master_recv(new_client, g_rw_buf, count);
	if (ret > 0 && copy_to_user(data, g_rw_buf, ret))
		ret = -EFAULT;
	mutex_unlock(&nxp_i2c_lock);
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

	g_rw_buf = kzalloc(RW_BUFFER_LENGTH, GFP_KERNEL);
	if (!g_rw_buf)
		return -ENOMEM;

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

	ret = misc_register(&AudDrv_nxpspk_device);
	if (ret) {
		pr_err("tfa9890: misc_register failed (%d)\n", ret);
		kfree(g_rw_buf);
		g_rw_buf = NULL;
		return ret;
	}
	pr_info("tfa9890: /dev/i2c0_tfa9890 registered (8KB buffer)\n");
	return 0;
}

static int NXPExtSpk_i2c_remove(struct i2c_client *client)
{
	misc_deregister(&AudDrv_nxpspk_device);
	kfree(g_rw_buf);
	g_rw_buf = NULL;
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
