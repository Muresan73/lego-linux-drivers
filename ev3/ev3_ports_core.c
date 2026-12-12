/*
 * Support for the input and output ports on LEGO MINDSTORMS EV3
 *
 * Copyright (C) 2013-2014,2016 David Lechner <david@lechnology.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.

 * This program is distributed "as is" WITHOUT ANY WARRANTY of any
 * kind, whether express or implied; without even the implied warranty
 * of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

/**
 * DOC: userspace
 *
 * By default, a sysfs device is created for each input and output port on the
 * EV3. See the `input ports`_ and `output ports`_ driver descriptions for more
 * information on how these work. There is a single module for input and output
 * ports named ``ev3_ports``.
 */

#include <linux/console.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <lego_port_class.h>

#include "ev3_ports.h"

static inline bool ev3_tty_is_console(const char *tty_name)
{
	struct console *con;
	char con_name[20];
	bool is_console = false;

	if (!tty_name)
		return false;

	console_list_lock();
	for_each_console(con) {
		snprintf(con_name, sizeof(con_name), "%s%d",
			 con->name, con->index);
		if (!strcmp(tty_name, con_name)) {
			is_console = true;
			break;
		}
	}
	console_list_unlock();

	return is_console;
}

#ifdef CONFIG_LEGOEV3_PORTS
/*
 * When this driver is built-in, it can probe before the serial console has
 * been registered. The live console list is empty then, so also check the
 * kernel command line. This prevents an input port that shares pins with the
 * console UART from muxing those pins away before the console comes up.
 */
static bool ev3_tty_is_boot_console(const char *tty_name)
{
	const char *cmdline = saved_command_line;
	size_t name_len;

	if (!cmdline || !tty_name)
		return false;

	name_len = strlen(tty_name);
	while ((cmdline = strstr(cmdline, "console="))) {
		const char *name = cmdline + strlen("console=");

		if (!strncmp(name, tty_name, name_len) &&
		    (!name[name_len] || name[name_len] == ',' ||
		     name[name_len] == ' '))
			return true;
		cmdline = name;
	}

	return false;
}
#endif

static inline bool ev3_tty_is_in_use(const char *tty_name)
{
	if (ev3_tty_is_console(tty_name))
		return true;
#ifdef CONFIG_LEGOEV3_PORTS
	return ev3_tty_is_boot_console(tty_name);
#else
	return false;
#endif
}

struct ev3_ports_child {
	struct list_head list;
	struct platform_device *pdev;
};

struct ev3_ports_data {
	struct list_head children;
};

static void ev3_ports_destroy_children(struct platform_device *pdev)
{
	struct ev3_ports_data *data = dev_get_drvdata(&pdev->dev);
	struct ev3_ports_child *child, *tmp;

	if (!data)
		return;

	list_for_each_entry_safe(child, tmp, &data->children, list) {
		list_del(&child->list);
		of_platform_device_destroy(&child->pdev->dev, NULL);
	}
}

static int ev3_ports_probe(struct platform_device *pdev)
{
	struct ev3_ports_data *data;
	struct ev3_ports_child *child_data;
	struct platform_device *child_pdev;
	struct device_node *child;
	const char *tty_name;
	int err;

	data = devm_kzalloc(&pdev->dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	INIT_LIST_HEAD(&data->children);
	dev_set_drvdata(&pdev->dev, data);

	for_each_available_child_of_node(pdev->dev.of_node, child) {
		/* ev3dev,tty-name property is optional */
		if (!of_property_read_string(child, "ev3dev,tty-name",
					     &tty_name) &&
		    ev3_tty_is_in_use(tty_name)) {
			pr_info("ev3-ports: skipping %s because %s is a console\n",
				of_node_full_name(child), tty_name);
			continue;
		}

		/*
		 * Create only the children that are safe to use. This avoids
		 * mutating the live device tree just to make the generic OF
		 * populate helper skip the console UART port.
		 */
		child_pdev = of_platform_device_create(child, NULL, &pdev->dev);
		if (!child_pdev) {
			dev_err(&pdev->dev, "Failed to create device for %s.\n",
				of_node_full_name(child));
			err = -ENODEV;
			goto err_destroy_children;
		}

		child_data = devm_kzalloc(&pdev->dev, sizeof(*child_data),
					  GFP_KERNEL);
		if (!child_data) {
			of_platform_device_destroy(&child_pdev->dev, NULL);
			err = -ENOMEM;
			goto err_destroy_children;
		}

		child_data->pdev = child_pdev;
		list_add_tail(&child_data->list, &data->children);
	}

	return 0;

err_destroy_children:
	ev3_ports_destroy_children(pdev);
	return err;
}

static void ev3_ports_remove(struct platform_device *pdev)
{
	ev3_ports_destroy_children(pdev);
}

static const struct of_device_id ev3_ports_dt_ids[] = {
	{ .compatible = "ev3dev,ev3-ports", },
	{ }
};
MODULE_DEVICE_TABLE(of, ev3_ports_dt_ids);

static struct platform_driver ev3_ports_driver = {
	.driver	= {
		.name	= "ev3-ports",
		.of_match_table = ev3_ports_dt_ids,
	},
	.probe	= ev3_ports_probe,
	.remove	= ev3_ports_remove,
};

struct dentry *ev3_ports_debug;
EXPORT_SYMBOL_GPL(ev3_ports_debug);

static int __init ev3_ports_driver_init(void)
{
	int err;

	err = platform_driver_register(&ev3_ports_driver);
	if (err)
		return err;

	ev3_ports_debug = debugfs_create_dir("ev3-ports", NULL);

	return 0;
}
module_init(ev3_ports_driver_init);

static void __exit ev3_ports_driver_exit(void)
{
	debugfs_remove(ev3_ports_debug);
	platform_driver_unregister(&ev3_ports_driver);
}
module_exit(ev3_ports_driver_exit);

MODULE_DESCRIPTION("Support for LEGO MINDSTORMS EV3 input and output ports.");
MODULE_AUTHOR("David Lechner <david@lechnology.com>");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:ev3-ports");
