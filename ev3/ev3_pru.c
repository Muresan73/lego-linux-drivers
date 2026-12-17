// SPDX-License-Identifier: GPL-2.0
/*
 * PRU Driver for LEGO MINDSTORMS EV3
 *
 * Copyright (C) 2018 David Lechner <david@lechnology.com>
 */

#include <linux/bitops.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/sw_trigger.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/rpmsg.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/workqueue.h>

/* from PRU */

#define EV3_PRU_TACHO_RING_BUF_SIZE 256 /* must be power of 2! */

enum ev3_pru_tacho_msg_type {
  /* Host >< PRU: request memory map address of ring buffer data */
  EV3_PRU_TACHO_MSG_DATA_ADDR,
};

struct ev3_pru_tacho_msg {
  uint32_t type;
  uint32_t value;
};

enum ev3_pru_tacho {
  EV3_PRU_TACHO_A,
  EV3_PRU_TACHO_B,
  EV3_PRU_TACHO_C,
  EV3_PRU_TACHO_D,
  NUM_EV3_PRU_TACHO
};

enum ev3_pru_pwm {
  EV3_PRU_PWM_0,
  EV3_PRU_PWM_1,
  EV3_PRU_PWM_2,
  EV3_PRU_PWM_3,
  NUM_EV3_PRU_PWM
};

struct ev3_pru_tacho_remote_data {
  uint32_t position[NUM_EV3_PRU_TACHO][EV3_PRU_TACHO_RING_BUF_SIZE];
  uint32_t timestamp[NUM_EV3_PRU_TACHO][EV3_PRU_TACHO_RING_BUF_SIZE];
  uint32_t head[NUM_EV3_PRU_TACHO];
  uint8_t pwm[NUM_EV3_PRU_PWM];
};

/* end from PRU */

struct ev3_pru_led {
  struct led_classdev cdev;
  char name[30];
  u8 idx;
};

#define EV3_PRU_FLAG_SETUP_QUEUED 0 /* bit in ev3_tacho_rpmsg_data.flags */

struct ev3_tacho_rpmsg_data {
  __iomem void *remote_data;
  struct iio_dev *indio_dev;
  struct iio_sw_trigger *sw_trigger;
  struct ev3_pru_led led[NUM_EV3_PRU_PWM];
  struct rpmsg_device *rpdev;
  struct work_struct setup_work;
  unsigned long flags;
  bool iio_registered;
  u32 last_value;
};

static int ev3_tacho_rpmsg_cb(struct rpmsg_device *rpdev, void *data, int len,
                              void *p, u32 src) {
  struct ev3_tacho_rpmsg_data *priv = dev_get_drvdata(&rpdev->dev);
  struct ev3_pru_tacho_msg *msg = data;

  dev_info(&rpdev->dev, "rpmsg cb: len=%d src=0x%x\n", len, src);

  if (len < sizeof(*msg))
    return -EINVAL;

  switch (msg->type) {
  case EV3_PRU_TACHO_MSG_DATA_ADDR:
    dev_info(&rpdev->dev, "rpmsg cb: data addr=0x%x\n", msg->value);
    /* only the first reply is used; setup must not run in this (IRQ thread)
     * context */
    if (!test_and_set_bit(EV3_PRU_FLAG_SETUP_QUEUED, &priv->flags)) {
      priv->last_value = msg->value;
      schedule_work(&priv->setup_work);
    }
    break;
  default:
    dev_warn(&rpdev->dev, "rpmsg cb: unknown msg type %u\n", msg->type);
    return -EINVAL;
  }

  return 0;
}

static void ev3_pru_led_brightness_set(struct led_classdev *led_cdev,
                                       enum led_brightness value) {
  struct ev3_pru_led *led = container_of(led_cdev, struct ev3_pru_led, cdev);
  struct ev3_tacho_rpmsg_data *priv =
      container_of(led, struct ev3_tacho_rpmsg_data, led[led->idx]);
  struct ev3_pru_tacho_remote_data *data = priv->remote_data;

  data->pwm[led->idx] = value;
}

static void ev3_pru_led_init_one(struct ev3_tacho_rpmsg_data *priv,
                                 enum ev3_pru_pwm pwm) {
  struct device *dev = &priv->rpdev->dev;
  int ret;

  snprintf(priv->led[pwm].name, 30, "led%d:%s:brick-status", pwm < 2 ? 0 : 1,
           ((pwm & 0x1) ^ ((pwm & 0x2) >> 1)) ? "green" : "red");
  priv->led[pwm].idx = pwm;
  priv->led[pwm].cdev.name = priv->led[pwm].name;
  priv->led[pwm].cdev.default_trigger = "mmc0";
  priv->led[pwm].cdev.brightness_set = ev3_pru_led_brightness_set;

  ret = led_classdev_register(dev, &priv->led[pwm].cdev);
  if (ret < 0) {
    dev_warn(dev, "Failed to register led %d (%d)\n", pwm, ret);
  }
}

static int ev3_pru_tacho_get_freq(struct ev3_pru_tacho_remote_data *data,
                                  enum ev3_pru_tacho index) {
  s32 head = data->head[index];
  s32 tail;
  s32 head_pos, tail_pos;
  u32 head_time, tail_time;
  u32 x = 0;

  head_pos = data->position[index][head];
  head_time = data->timestamp[index][head];

  do {
    /*
     * tacho counts are not equidistant, so we need to use multiple
     * of 4 to get accurate values
     */
    x += 4;

    tail = (head - x) & (EV3_PRU_TACHO_RING_BUF_SIZE - 1);

    tail_pos = data->position[index][tail];
    tail_time = data->timestamp[index][tail];

    if (head_pos == tail_pos)
      return 0;

    /*
     * we need delta_t to be >= 20ms to be reasonably accurate.
     * timer is 24MHz, thus * 3 / 125 converts to ns
     */
    if (head_time - tail_time >= 20 * NSEC_PER_MSEC * 3 / 125)
      break;
  } while (x < 64);

  /* avoid divide by 0 - motor probably hasn't moved yet */
  if (head_time == tail_time)
    return 0;

  /* timer is 24MHz */
  return div_s64((s64)(head_pos - tail_pos) * 24000000, head_time - tail_time);
}

static irqreturn_t ev3_pru_tacho_trigger_handler(int irq, void *p) {
  struct iio_poll_func *pf = p;
  struct iio_dev *indio_dev = pf->indio_dev;
  struct ev3_tacho_rpmsg_data *priv = iio_priv(indio_dev);
  struct ev3_pru_tacho_remote_data *data = priv->remote_data;
  s32 buffer[8];
  unsigned long scan_mask =
      indio_dev->active_scan_mask ? *indio_dev->active_scan_mask : 0;
  int i = 0;

  if (scan_mask & BIT(0))
    buffer[i++] = data->position[0][data->head[0]];
  if (scan_mask & BIT(1))
    buffer[i++] = ev3_pru_tacho_get_freq(data, 0);
  if (scan_mask & BIT(2))
    buffer[i++] = data->position[1][data->head[1]];
  if (scan_mask & BIT(3))
    buffer[i++] = ev3_pru_tacho_get_freq(data, 1);
  if (scan_mask & BIT(4))
    buffer[i++] = data->position[2][data->head[2]];
  if (scan_mask & BIT(5))
    buffer[i++] = ev3_pru_tacho_get_freq(data, 2);
  if (scan_mask & BIT(6))
    buffer[i++] = data->position[3][data->head[3]];
  if (scan_mask & BIT(7))
    buffer[i++] = ev3_pru_tacho_get_freq(data, 3);

  iio_push_to_buffers(indio_dev, buffer);
  iio_trigger_notify_done(indio_dev->trig);

  return IRQ_HANDLED;
}

static int ev3_pru_tacho_read_raw(struct iio_dev *indio_dev,
                                  const struct iio_chan_spec *chan, int *val,
                                  int *val2, long mask) {
  struct ev3_tacho_rpmsg_data *priv = iio_priv(indio_dev);
  struct ev3_pru_tacho_remote_data *data = priv->remote_data;

  switch (mask) {
  case IIO_CHAN_INFO_RAW:
    switch (chan->type) {
    case IIO_COUNT:
      *val = data->position[chan->channel][data->head[chan->channel]];
      return IIO_VAL_INT;
    default:
      break;
    }
    break;
  case IIO_CHAN_INFO_PROCESSED:
    switch (chan->type) {
    case IIO_ANGL_VEL:
      *val = ev3_pru_tacho_get_freq(data, chan->channel);
      return IIO_VAL_INT;
    default:
      break;
    }
    break;
  }

  return -EINVAL;
}

#define EV3_PRU_IIO_MOTOR(n)                                                   \
  {                                                                            \
      .type = IIO_COUNT,                                                       \
      .indexed = 1,                                                            \
      .channel = EV3_PRU_TACHO_##n,                                            \
      .scan_index = EV3_PRU_TACHO_##n * 2,                                     \
      .scan_type =                                                             \
          {                                                                    \
              .sign = 's',                                                     \
              .realbits = 32,                                                  \
              .storagebits = 32,                                               \
          },                                                                   \
      .info_mask_separate = BIT(IIO_CHAN_INFO_RAW),                            \
      .datasheet_name = "Motor##n",                                            \
  },                                                                           \
  {                                                                            \
    .type = IIO_ANGL_VEL, .indexed = 1, .channel = EV3_PRU_TACHO_##n,          \
    .scan_index = EV3_PRU_TACHO_##n * 2 + 1,                                   \
    .scan_type =                                                               \
        {                                                                      \
            .sign = 's',                                                       \
            .realbits = 32,                                                    \
            .storagebits = 32,                                                 \
        },                                                                     \
    .info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),                        \
    .datasheet_name = "Motor##n",                                              \
  }

static const struct iio_chan_spec ev3_tacho_rpmsg_channels[] = {
    EV3_PRU_IIO_MOTOR(A),
    EV3_PRU_IIO_MOTOR(B),
    EV3_PRU_IIO_MOTOR(C),
    EV3_PRU_IIO_MOTOR(D),
};

static const struct iio_info ev3_pru_tacho_iio_info = {
    .read_raw = ev3_pru_tacho_read_raw,
};

/*
 * There is no exported API for changing the sampling frequency of an hrtimer
 * trigger, but the trigger exposes the standard sampling_frequency attribute.
 * Call its store callback directly to get the polling rate we need.
 */
static int ev3_pru_tacho_set_poll_rate(struct iio_trigger *trig,
                                       unsigned int hz) {
  const struct attribute_group **groups;
  const struct device_attribute *attr;
  char buf[16];
  int len;

  len = snprintf(buf, sizeof(buf), "%u", hz);
  for (groups = trig->dev.groups; groups && *groups; groups++) {
    unsigned int i;

    for (i = 0; (*groups)->attrs && (*groups)->attrs[i]; i++) {
      attr = (const struct device_attribute *)(*groups)->attrs[i];
      if (!strcmp(attr->attr.name, "sampling_frequency") && attr->store) {
        ssize_t ret =
            attr->store(&trig->dev, (struct device_attribute *)attr, buf, len);

        return ret < 0 ? ret : 0;
      }
    }
  }

  return -ENOENT;
}

static void ev3_tacho_rpmsg_setup(struct work_struct *work) {
  struct ev3_tacho_rpmsg_data *priv =
      container_of(work, struct ev3_tacho_rpmsg_data, setup_work);
  struct device *dev = &priv->rpdev->dev;
  struct iio_dev *indio_dev = priv->indio_dev;
  struct device_node *np;
  int i, ret;

  dev_info(dev, "PRU replied data addr=0x%x\n", priv->last_value);
  priv->remote_data = devm_ioremap(dev, priv->last_value,
                                   sizeof(struct ev3_pru_tacho_remote_data));
  if (!priv->remote_data)
    return;

  memset_io(priv->remote_data, 0, sizeof(struct ev3_pru_tacho_remote_data));

  ret = devm_iio_triggered_buffer_setup(dev, indio_dev, NULL,
                                        &ev3_pru_tacho_trigger_handler, NULL);
  if (ret) {
    dev_err(dev, "Failed to setup triggered buffer.\n");
    return;
  }

  /*
   * The rpmsg device created from the PRU's name service announcement
   * has no firmware node, so the IIO device would not be found by the
   * io-channels phandles in the output port and motor device nodes.
   */
  np = of_find_compatible_node(NULL, NULL, "ev3dev,ev3-pru-tacho");
  if (np) {
    device_set_node(&indio_dev->dev, of_fwnode_handle(of_node_get(np)));
    of_node_put(np);
  } else {
    dev_warn(dev, "Could not find ev3dev,ev3-pru-tacho node\n");
  }

  ret = iio_device_register(indio_dev);
  if (ret < 0) {
    dev_err(dev, "iio_device_register failed: %d\n", ret);
    return;
  }
  priv->iio_registered = true;
  dev_info(dev, "iio device registered (%s)\n", dev_name(&indio_dev->dev));

  /* Hack to create continuous polling mode */

  priv->sw_trigger =
      iio_sw_trigger_create("hrtimer", dev_name(&indio_dev->dev));
  if (IS_ERR(priv->sw_trigger)) {
    dev_err(dev, "failed to create hrtimer trigger: %ld\n",
            PTR_ERR(priv->sw_trigger));
    iio_device_unregister(indio_dev);
    priv->iio_registered = false;
    return;
  }

  ret = ev3_pru_tacho_set_poll_rate(priv->sw_trigger->trigger, 500);
  if (ret < 0) {
    dev_err(dev, "failed to set trigger poll rate: %d\n", ret);
    iio_sw_trigger_destroy(priv->sw_trigger);
    priv->sw_trigger = NULL;
    iio_device_unregister(indio_dev);
    priv->iio_registered = false;
    return;
  }

  iio_trigger_set_immutable(indio_dev, priv->sw_trigger->trigger);

  /* setting the trigger will start sampling */
  indio_dev->trig = iio_trigger_get(priv->sw_trigger->trigger);

  np = of_find_node_by_name(NULL, "leds");
  if (np)
    for (i = 0; i < NUM_EV3_PRU_PWM; i++)
      ev3_pru_led_init_one(priv, i);

  dev_info(dev, "setup complete\n");
}

static int ev3_tacho_rpmsg_probe(struct rpmsg_device *rpdev) {
  struct ev3_pru_tacho_msg msg = {.type = EV3_PRU_TACHO_MSG_DATA_ADDR};
  struct device *dev = &rpdev->dev;
  struct iio_dev *indio_dev;
  struct ev3_tacho_rpmsg_data *priv;
  int ret;

  /*
   * NOTE: probe runs in the vring IRQ thread (the NS announcement creates
   * the channel from there), so it must NOT wait for the PRU reply: that
   * reply is delivered by this very thread. The reply is handled in the
   * rpmsg callback which queues ev3_tacho_rpmsg_setup().
   */
  dev_info(dev, "probe start: src=0x%x dst=0x%x\n", rpdev->src, rpdev->dst);
  dev_info(dev, "new channel: 0x%x -> 0x%x!\n", rpdev->src, rpdev->dst);

  indio_dev = devm_iio_device_alloc(dev, sizeof(*priv));
  if (!indio_dev)
    return -ENOMEM;

  priv = iio_priv(indio_dev);
  priv->indio_dev = indio_dev;
  priv->rpdev = rpdev;

  indio_dev->modes = INDIO_DIRECT_MODE | INDIO_BUFFER_SOFTWARE;
  indio_dev->name = "ev3-tacho";
  indio_dev->dev.parent = dev;
  indio_dev->info = &ev3_pru_tacho_iio_info;
  indio_dev->channels = ev3_tacho_rpmsg_channels;
  indio_dev->num_channels = ARRAY_SIZE(ev3_tacho_rpmsg_channels);

  INIT_WORK(&priv->setup_work, ev3_tacho_rpmsg_setup);

  dev_set_drvdata(dev, priv);

  dev_info(dev, "sending DATA_ADDR request (len=%zu)\n", sizeof(msg));
  ret = rpmsg_send(rpdev->ept, &msg, sizeof(msg));
  if (ret < 0) {
    dev_err(dev, "rpmsg_send failed: %d\n", ret);
    return ret;
  }
  dev_info(dev, "rpmsg_send ok; setup continues when the PRU replies\n");
  return 0;
}

static void ev3_tacho_rpmsg_remove(struct rpmsg_device *rpdev) {
  struct device *dev = &rpdev->dev;
  struct ev3_tacho_rpmsg_data *priv = dev_get_drvdata(dev);

  /*
   * Need to manually call this now to prevent crash. If we don't rproc
   * device can be removed before iio device while we are still receiving
   * rpmsg callbacks. By forcing iio removal here, all buffers will be
   * removed and the PRU will be instructed to stop sending messages.
   */
  cancel_work_sync(&priv->setup_work);
  if (priv->iio_registered)
    iio_device_unregister(priv->indio_dev);

  if (priv->sw_trigger) {
    if (priv->indio_dev->trig) {
      iio_trigger_put(priv->indio_dev->trig);
      priv->indio_dev->trig = NULL;
    }
    iio_sw_trigger_destroy(priv->sw_trigger);
    priv->sw_trigger = NULL;
  }

  dev_info(&rpdev->dev, "rpmsg sample client driver is removed\n");
}

static struct rpmsg_device_id ev3_tacho_rpmsg_id_table[] = {
    {.name = "ev3-tacho-rpmsg"},
    {},
};
MODULE_DEVICE_TABLE(rpmsg, ev3_tacho_rpmsg_id_table);

static struct of_device_id ev3_tacho_of_id_table[] = {
    {.compatible = "ev3dev,ev3-pru-tacho"},
    {},
};
MODULE_DEVICE_TABLE(of, ev3_tacho_of_id_table);

static struct rpmsg_driver ev3_tacho_rpmsg_client = {
    .drv.name = KBUILD_MODNAME,
    .drv.of_match_table = ev3_tacho_of_id_table,
    .id_table = ev3_tacho_rpmsg_id_table,
    .probe = ev3_tacho_rpmsg_probe,
    .callback = ev3_tacho_rpmsg_cb,
    .remove = ev3_tacho_rpmsg_remove,
};
module_rpmsg_driver(ev3_tacho_rpmsg_client);

MODULE_DESCRIPTION("PRU driver for LEGO MINDSTORMS EV3");
MODULE_AUTHOR("David Lechner <david@lechnology.com>");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("rpmsg:ev3-tacho-rpmsg");
