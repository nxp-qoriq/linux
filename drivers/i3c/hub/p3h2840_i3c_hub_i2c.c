// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright 2026 NXP
 * This P3H2X4X driver file implements transparent I2C target ports. When the
 * hub is attached to an upstream I2C bus, each "i2c@N" target port is exposed
 * as one channel of an I2C mux. Selecting a channel connects only that target
 * port to the hub network, so the downstream devices are addressed directly
 * on the upstream bus.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/i2c-mux.h>
#include <linux/mfd/p3h2840.h>
#include <linux/regmap.h>

#include "p3h2840_i3c_hub.h"

/* Target ports powered from TP_VCCIO0 and TP_VCCIO1 respectively. */
#define P3H2X4X_TP_VCCIO0_PORTS		(GENMASK(5, 4) | GENMASK(1, 0))
#define P3H2X4X_TP_VCCIO1_PORTS		(GENMASK(7, 6) | GENMASK(3, 2))

/* Hub network ownership polling. */
#define P3H2X4X_CP_MUX_POLL_US		100
#define P3H2X4X_CP_MUX_TIMEOUT_US	10000

/* Settling time for the target port I/O after the mode change. */
#define P3H2X4X_I2C_SETTLE_US		5000

static u8 p3h2x4x_i2c_port_mask(struct p3h2x4x_i3c_hub_dev *hub)
{
	struct p3h2x4x *p3h2x4x = dev_get_drvdata(hub->dev->parent);
	u8 ports = 0;
	int tp;

	for (tp = 0; tp < p3h2x4x->num_target_ports; tp++) {
		if (hub->tp_bus[tp].of_node &&
		    hub->hub_config.tp_config[tp].mode == P3H2X4X_TP_MODE_I2C)
			ports |= BIT(tp);
	}

	return ports;
}

/**
 * p3h2x4x_configure_i2c_mode - prepare the hub for transparent I2C target ports.
 * @hub: P3H2x4x hub device.
 *
 * Called with the protected registers unlocked, before the pull-up, drive
 * strength and target port I/O mode are configured. CP_CONF and
 * NET_MODE_CONF are dedicated per controller port, so these writes configure
 * the controller port this driver is attached through.
 *
 * Return: 0 in case of success, negative error code on failure.
 */
int p3h2x4x_configure_i2c_mode(struct p3h2x4x_i3c_hub_dev *hub)
{
	u8 ports = p3h2x4x_i2c_port_mask(hub);
	unsigned int mask;
	int ret;

	if (!ports)
		return 0;

	if (!hub->i2c_client)
		return -EINVAL;

	/*
	 * Disconnect every target port from the hub network before any
	 * controller port or target port electrical setting is changed.
	 */
	ret = regmap_write(hub->regmap, P3H2X4X_TP_NET_CON_CONF, 0);
	if (ret)
		return ret;

	/*
	 * Put the controller port in open-drain only mode. CP_OD_MANUAL stops
	 * the hub from clearing CP_OD_ONLY by itself when it sees a CCC or
	 * the 0x7e broadcast address.
	 */
	mask = P3H2X4X_CP_OD_ONLY | P3H2X4X_CP_OD_MANUAL;
	ret = regmap_update_bits(hub->regmap, P3H2X4X_CP_CONF, mask, mask);
	if (ret)
		return ret;

	/* Let the hub network follow the controller port; do not force I3C. */
	ret = regmap_clear_bits(hub->regmap, P3H2X4X_NET_MODE_CONF,
				P3H2X4X_NET_ALWAYS_I3C | P3H2X4X_NET_PROTOCOL);
	if (ret)
		return ret;

	/* GPIO mode has priority over hub network connectivity. */
	return regmap_clear_bits(hub->regmap, P3H2X4X_TP_GPIO_MODE_EN, ports);
}

static struct p3h2x4x_i3c_hub_dev *p3h2x4x_i2c_mux_to_hub(struct i2c_mux_core *muxc)
{
	return *(struct p3h2x4x_i3c_hub_dev **)i2c_mux_priv(muxc);
}

static int p3h2x4x_i2c_mux_select(struct i2c_mux_core *muxc, u32 chan)
{
	struct p3h2x4x_i3c_hub_dev *hub = p3h2x4x_i2c_mux_to_hub(muxc);
	unsigned int status;
	int ret;

	/*
	 * The CP_SEL pin or the other controller port can take the hub
	 * network away. Refuse the transfer if this controller port does not
	 * own it.
	 */
	ret = regmap_read(hub->regmap, P3H2X4X_CP_MUX_STS, &status);
	if (ret)
		return ret;

	if (!(status & P3H2X4X_CONTROLLER_PORT_MUX_CONNECTION_STATUS)) {
		dev_err_ratelimited(hub->dev,
				    "Hub network not owned by this controller port\n");
		return -EBUSY;
	}

	/* Connect only the selected target port; all others stay isolated. */
	return regmap_write(hub->regmap, P3H2X4X_TP_NET_CON_CONF, BIT(chan));
}

static int p3h2x4x_i2c_mux_deselect(struct i2c_mux_core *muxc, u32 chan)
{
	struct p3h2x4x_i3c_hub_dev *hub = p3h2x4x_i2c_mux_to_hub(muxc);
	int ret;

	ret = regmap_write(hub->regmap, P3H2X4X_TP_NET_CON_CONF, 0);
	if (ret)
		dev_err_ratelimited(hub->dev,
				    "Failed to disconnect I2C target port %u: %d\n",
				    chan, ret);

	return ret;
}

static void p3h2x4x_unregister_i2c_mux(void *data)
{
	i2c_mux_del_adapters(data);
}

void p3h2x4x_release_i2c_network(void *data)
{
	struct p3h2x4x_i3c_hub_dev *hub = data;
	int ret;

	ret = regmap_write(hub->regmap, P3H2X4X_TP_NET_CON_CONF, 0);
	if (ret)
		dev_warn(hub->dev, "Failed to disconnect I2C target ports: %d\n",
			 ret);

	/*
	 * Drop the software request for the hub network. If the CP_SEL pin is
	 * driven, the pin keeps selecting the controller port.
	 */
	ret = regmap_write(hub->regmap, P3H2X4X_CP_MUX_SET, 0);
	if (ret)
		dev_warn(hub->dev, "Failed to release the hub network: %d\n",
			 ret);
}

static void p3h2x4x_i2c_check_power_good(struct p3h2x4x_i3c_hub_dev *hub,
					 u8 ports)
{
	unsigned int status;

	if (regmap_read(hub->regmap, P3H2X4X_LDO_AND_CPSEL_STS, &status)) {
		dev_warn(hub->dev, "Failed to read the power good status\n");
		return;
	}

	/*
	 * A domain outside about +/-12% of the voltage set in VCCIO_LDO_CONF
	 * is not power good. Downstream devices usually do not answer then,
	 * so report it to make the cause visible.
	 */
	if ((ports & P3H2X4X_TP_VCCIO0_PORTS) &&
	    !(status & P3H2X4X_VCCIO0_PWR_GOOD))
		dev_warn(hub->dev,
			 "TP_VCCIO0 (target ports 0/1/4/5) is not power good\n");

	if ((ports & P3H2X4X_TP_VCCIO1_PORTS) &&
	    !(status & P3H2X4X_VCCIO1_PWR_GOOD))
		dev_warn(hub->dev,
			 "TP_VCCIO1 (target ports 2/3/6/7) is not power good\n");
}

/**
 * p3h2x4x_tp_i2c_algo - register I2C mux channels for transparent I2C target ports.
 * @hub: P3H2x4x hub device.
 *
 * Return: 0 in case of success, negative error code on failure.
 */
int p3h2x4x_tp_i2c_algo(struct p3h2x4x_i3c_hub_dev *hub)
{
	struct p3h2x4x *p3h2x4x = dev_get_drvdata(hub->dev->parent);
	struct p3h2x4x_i3c_hub_dev **priv;
	struct i2c_mux_core *muxc;
	unsigned int status;
	u8 ports;
	int ret, tp;

	ports = p3h2x4x_i2c_port_mask(hub);
	if (!ports)
		return 0;

	if (!hub->i2c_client)
		return -EINVAL;

	/*
	 * p3h2x4x_configure_tp() already requested the hub network. The hub
	 * grants it only once both controller ports are idle.
	 */
	ret = regmap_read_poll_timeout(hub->regmap, P3H2X4X_CP_MUX_STS, status,
				       status & P3H2X4X_CONTROLLER_PORT_MUX_CONNECTION_STATUS,
				       P3H2X4X_CP_MUX_POLL_US,
				       P3H2X4X_CP_MUX_TIMEOUT_US);
	if (ret) {
		if (ret == -ETIMEDOUT)
			ret = -EBUSY;

		return dev_err_probe(hub->dev, ret,
				     "Hub network not granted to this controller port\n");
	}

	/* Supplies are already enabled; let the target port I/O settle. */
	fsleep(P3H2X4X_I2C_SETTLE_US);

	p3h2x4x_i2c_check_power_good(hub, ports);

	/*
	 * Mux-locked: select and deselect reach the hub through the same
	 * parent adapter, so the parent lock is not held across the whole
	 * select, transfer and deselect sequence. Other parent bus traffic
	 * can therefore run while a target port is connected. The I2C core
	 * rejects downstream addresses that are already in use on the parent
	 * bus.
	 */
	muxc = i2c_mux_alloc(hub->i2c_client->adapter, hub->dev,
			     hweight8(ports), sizeof(*priv), I2C_MUX_LOCKED,
			     p3h2x4x_i2c_mux_select, p3h2x4x_i2c_mux_deselect);
	if (!muxc)
		return -ENOMEM;

	priv = i2c_mux_priv(muxc);
	*priv = hub;

	/*
	 * Registered after p3h2x4x_release_i2c_network(), so on probe failure
	 * or removal the downstream adapters are deleted before the target
	 * ports are disconnected, the network is released and the supplies
	 * are disabled.
	 */
	ret = devm_add_action_or_reset(hub->dev, p3h2x4x_unregister_i2c_mux,
				       muxc);
	if (ret)
		return ret;

	for (tp = 0; tp < p3h2x4x->num_target_ports; tp++) {
		if (!(ports & BIT(tp)))
			continue;

		ret = i2c_mux_add_adapter(muxc, 0, tp);
		if (ret)
			return dev_err_probe(hub->dev, ret,
					     "Failed to register I2C target port %d\n",
					     tp);
	}

	return 0;
}
