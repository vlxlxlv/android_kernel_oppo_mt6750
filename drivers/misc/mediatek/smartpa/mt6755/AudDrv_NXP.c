/*
 * NXP TFA9890 SmartPA I2C driver for OPPO A1601 (MT6750/MT6755)
 * Exposes /dev/i2c0_tfa9890 on I2C0 0x35 (write 0x6a / read 0x6b).
 * Uses MTK I2C DMA for transfers >= 8 bytes (FIFO limit is 8 bytes).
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
#include <linux/dma-mapping.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/uaccess.h>
#include "AudDrv_NXP_ioctl.h"

#define NXPEXTSPK_I2C_DEVNAME "i2c_TFA98XX"
#define RW_BUFFER_LENGTH 8192
#define MTK_I2C_DMA_THRES 8
#define I2C_MASTER_CLOCK 350
#define I2C_RETRY_CNT 5

static struct i2c_client *new_client;
static u8 *g_dma_va;
static dma_addr_t g_dma_pa;
static DEFINE_MUTEX(nxp_i2c_lock);

static int nxp_i2c_dma_write(struct i2c_client *client, size_t len)
{
	int retry;
	struct i2c_msg msg = {
		.addr = (client->addr & I2C_MASK_FLAG) | I2C_ENEXT_FLAG | I2C_DMA_FLAG,
		.flags = 0,
		.len = len,
		.buf = (u8 *)(uintptr_t)g_dma_pa,
		.timing = I2C_MASTER_CLOCK,
		.ext_flag = I2C_DMA_FLAG,
	};

	for (retry = 0; retry < I2C_RETRY_CNT; retry++) {
		if (i2c_transfer(client->adapter, &msg, 1) == 1)
			return (int)len;
		mdelay(5);
	}
	pr_err("tfa9890: dma write failed (len=%zu)\n", len);
	return -EIO;
}

static int nxp_i2c_dma_read(struct i2c_client *client, size_t len)
{
	int ret;
	struct i2c_msg msg = {
		.addr = (client->addr & I2C_MASK_FLAG) | I2C_DMA_FLAG,
		.flags = I2C_M_RD,
		.len = len,
		.buf = (u8 *)(uintptr_t)g_dma_pa,
		.timing = I2C_MASTER_CLOCK,
		.ext_flag = I2C_DMA_FLAG,
	};

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret == 1)
		return (int)len;
	pr_err("tfa9890: dma read failed (len=%zu, ret=%d)\n", len, ret);
	return (ret < 0) ? ret : -EIO;
}

static int AudDrv_nxpspk_open(struct inode *inode, struct file *fp)
{
	return 0;
}

static ssize_t AudDrv_nxpspk_write(struct file *fp, const char __user *data,
				   size_t count, loff_t *offset)
{
	int ret;

	if (!new_client || !g_dma_va)
		return -ENODEV;
	if (count == 0)
		return 0;
	if (count > RW_BUFFER_LENGTH)
		count = RW_BUFFER_LENGTH;

	mutex_lock(&nxp_i2c_lock);
	if (copy_from_user(g_dma_va, data, count)) {
		mutex_unlock(&nxp_i2c_lock);
		return -EFAULT;
	}
	new_client->timing = I2C_MASTER_CLOCK;
	if (count < MTK_I2C_DMA_THRES)
		ret = i2c_master_send(new_client, g_dma_va, count);
	else
		ret = nxp_i2c_dma_write(new_client, count);
	mutex_unlock(&nxp_i2c_lock);
	return ret;
}

static ssize_t AudDrv_nxpspk_read(struct file *fp, char __user *data,
				  size_t count, loff_t *offset)
{
	int ret;

	if (!new_client || !g_dma_va)
		return -ENODEV;
	if (count == 0)
		return 0;
	if (count > RW_BUFFER_LENGTH)
		count = RW_BUFFER_LENGTH;

	mutex_lock(&nxp_i2c_lock);
	new_client->timing = I2C_MASTER_CLOCK;
	if (count < MTK_I2C_DMA_THRES)
		ret = i2c_master_recv(new_client, g_dma_va, count);
	else
		ret = nxp_i2c_dma_read(new_client, count);
	if (ret > 0 && copy_to_user(data, g_dma_va, ret))
		ret = -EFAULT;
	mutex_unlock(&nxp_i2c_lock);
	return ret;
}

static long AudDrv_nxpspk_ioctl(struct file *fp, unsigned int cmd, unsigned long arg)
{
	switch (cmd) {
	case I2C_SLAVE:
	case I2C_SLAVE_FORCE:
		/* Keep fixed 0x35 slave addr for OPPO 15131 (matching 3.10) */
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
	client->timing = I2C_MASTER_CLOCK;

	if (!client->dev.coherent_dma_mask)
		client->dev.coherent_dma_mask = DMA_BIT_MASK(32);

	g_dma_va = dma_alloc_coherent(&client->dev, RW_BUFFER_LENGTH,
				      &g_dma_pa, GFP_KERNEL | GFP_DMA32);
	if (!g_dma_va) {
		pr_err("tfa9890: dma_alloc_coherent failed\n");
		return -ENOMEM;
	}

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
		dma_free_coherent(&client->dev, RW_BUFFER_LENGTH, g_dma_va, g_dma_pa);
		g_dma_va = NULL;
		return ret;
	}
	pr_info("tfa9890: /dev/i2c0_tfa9890 registered (DMA pa=0x%pad, 8KB)\n", &g_dma_pa);
	return 0;
}

static int NXPExtSpk_i2c_remove(struct i2c_client *client)
{
	misc_deregister(&AudDrv_nxpspk_device);
	if (g_dma_va) {
		dma_free_coherent(&client->dev, RW_BUFFER_LENGTH, g_dma_va, g_dma_pa);
		g_dma_va = NULL;
		g_dma_pa = 0;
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
