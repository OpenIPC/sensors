#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/uaccess.h>
#include "drv_sensor_common.h"
#include "drv_sensor.h"

#define DEVICE_NAME "srcfg"

static DEFINE_MUTEX(srcfg_lock);
static ss_cus_sensor *srcfg_handle;
static int srcfg_bus;

static const CUS_MCLK_FREQ srcfg_mclk[] = {
	CUS_CMU_CLK_27MHZ,
	CUS_CMU_CLK_72MHZ,
	CUS_CMU_CLK_61P7MHZ,
	CUS_CMU_CLK_54MHZ,
	CUS_CMU_CLK_48MHZ,
	CUS_CMU_CLK_43P2MHZ,
	CUS_CMU_CLK_36MHZ,
	CUS_CMU_CLK_24MHZ,
	CUS_CMU_CLK_21P6MHZ,
	CUS_CMU_CLK_12MHZ,
	CUS_CMU_CLK_5P4MHZ,
};

static int srcfg_init_handle(ss_cus_sensor *handle) {
	handle->sif_bus = srcfg_bus;
	srcfg_handle = handle;

	return SUCCESS;
}

static int do_sensor_cfg(int SnrIdx, int BusType, int LaneNum, int MclkIdx, int Pdwn, int Rst) {
	ISensorIfAPI *sensor_if;
	int on = MclkIdx >= 0 && MclkIdx < ARRAY_SIZE(srcfg_mclk);
	int ret = 0;

	srcfg_bus = BusType;
	srcfg_handle = NULL;
	if (DRV_SENSOR_IfRegisterSensorDriver(SnrIdx, srcfg_init_handle) || !srcfg_handle) {
		printk("Sensor pad %d is in use, unload its driver first\n", SnrIdx);
		return -EBUSY;
	}

	sensor_if = srcfg_handle->sensor_if_api;
	if (sensor_if->SetIOPad(SnrIdx, BusType, LaneNum) ||
	    sensor_if->MCLK(SnrIdx, on, srcfg_mclk[on ? MclkIdx : 0]) ||
	    sensor_if->PowerOff(SnrIdx, Pdwn ? 1 : 0) ||
	    sensor_if->Reset(SnrIdx, Rst ? 1 : 0))
		ret = -EIO;

	DRV_SENSOR_IfRelease(SnrIdx);

	printk("Sensor configuration: ID=%d, Bus=%d, Lane=%d, MCLK=%d, PWD_PIN=%d, RST_PIN=%d%s\n",
		SnrIdx, BusType, LaneNum, MclkIdx, Pdwn, Rst, ret ? ": failed" : "");

	return ret;
}

static ssize_t srcfg_write(struct file *filp, const char __user *buff, size_t count, loff_t *ppos) {
	char srcfg[64];
	int SnrIdx, BusType, LaneNum, MclkIdx, Pdwn, Rst;
	int ret;

	if (count >= sizeof(srcfg))
		return -EINVAL;

	if (copy_from_user(srcfg, buff, count))
		return -EFAULT;
	srcfg[count] = '\0';

	if (!strncmp(srcfg, "help", 4)) {
		printk("config SensorId BusType LaneNum MclkIdx PwdPin RstPin\n"
			" -SensorId Select sensor ID 0~3\n"
			" -BusType Select sensor bus type 0:Parallel, 1:MIPI, 2:BT601, 3:BT656, 4:BT1120, 5:LVDS\n"
			" -LaneNum Lane number\n"
			" -MclkIdx 0:27MHz, 1:72MHz, 2:61.7MHz, 3:54MHz, 4:48MHz, 5:43.2MHz, 6:36MHz, 7:24MHz, 8:21.6MHz, 9:12MHz, 10:5.4MHz, 999:MCLK off\n"
			" -PwdPin sensor power down pin 0:low 1:high\n"
			" -RstPin sensor reset pin 0:low 1:high\n");
		return count;
	}

	if (sscanf(srcfg, "%*s %d %d %d %d %d %d", &SnrIdx, &BusType, &LaneNum, &MclkIdx, &Pdwn, &Rst) != 6)
		return -EINVAL;

	if (SnrIdx < 0 || SnrIdx > 3 || BusType < 0 || BusType > 5)
		return -EINVAL;

	mutex_lock(&srcfg_lock);
	ret = do_sensor_cfg(SnrIdx, BusType, LaneNum, MclkIdx, Pdwn, Rst);
	mutex_unlock(&srcfg_lock);

	return ret ? ret : count;
}

static const struct file_operations srcfg_fops = {
	.owner = THIS_MODULE,
	.write = srcfg_write,
};

static struct miscdevice srcfg_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = DEVICE_NAME,
	.fops = &srcfg_fops,
};

static int __init srcfg_init(void) {
	int ret = misc_register(&srcfg_miscdev);

	if (ret < 0)
		printk("Cannot register driver %s\n", DEVICE_NAME);

	return ret;
}

static void __exit srcfg_exit(void) {
	misc_deregister(&srcfg_miscdev);
}

module_init(srcfg_init);
module_exit(srcfg_exit);

MODULE_DESCRIPTION("srcfg driver");
MODULE_AUTHOR("SigmaStar");
MODULE_LICENSE("GPL");
