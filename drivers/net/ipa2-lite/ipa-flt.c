// SPDX-License-Identifier: GPL-2.0-only
/*
 * Uplink filter rules from the modem. Once a data call is up, the modem sends the rules for the AP's transmit
 * pipe (QMI INSTALL_FILTER_RULE); they route the AP's QMAP traffic to the modem. They are installed as a system
 * memory filter table of the transmit pipe, and the modem is told where each rule went (FILTER_INSTALLED_NOTIF).
 *
 * The rule encoding follows ipa_generate_hw_rule_from_eq() and the rule handling follows
 * copy_ul_filter_rule_to_ipa() and wwan_add_ul_flt_rule_to_ipa() of the msm-3.10 IPA v2 driver:
 * Copyright (c) 2012-2016, The Linux Foundation. All rights reserved.
 */
#include <linux/device.h>
#include <linux/module.h>
#include <linux/slab.h>

#include "ipa.h"
#include "ipa-flt-qmi.h"

#define IPA_FLT_RULE_MAX_SZ	192
#define IPA_FLT_HANDLE_START	69	/* UL_FILTER_RULE_HANDLE_START */

static int v6_route = 1;
module_param(v6_route, int, 0644);
MODULE_PARM_DESC(v6_route, "route table of the IPv6 catch-all: 1 = the modem's WAN path (default); 2 is its local path, which drops global-source packets; -1 = the last IPv4 rule's");

enum {
	QMI_IPA_IP_TYPE_V4 = 1,
	QMI_IPA_IP_TYPE_V6 = 2,
};

static u8 *w8(u8 *b, u8 v)
{
	*b++ = v;
	return b;
}

static u8 *w16(u8 *b, u16 v)
{
	*b++ = v;
	*b++ = v >> 8;
	return b;
}

static u8 *w32(u8 *b, u32 v)
{
	b = w16(b, v);
	return w16(b, v >> 16);
}

/* The rule buffers start word aligned, so the offset from the start decides the padding */
static u8 *pad(u8 *b, const u8 *start)
{
	while ((b - start) & 3)
		*b++ = 0;
	return b;
}

static u8 *meq32(u8 *b, const u8 *s, const struct ipa_ipfltr_mask_eq_32_type_v01 *e)
{
	b = w8(b, e->offset);
	b = w32(b, e->mask);
	b = w32(b, e->value);
	return pad(b, s);
}

static u8 *meq128(u8 *b, const u8 *s, const struct ipa_ipfltr_mask_eq_128_type_v01 *e)
{
	int i;

	b = w8(b, e->offset);
	for (i = 0; i < 16; i++)
		b = w8(b, e->mask[i]);
	for (i = 0; i < 16; i++)
		b = w8(b, e->value[i]);
	return pad(b, s);
}

static u8 *range16(u8 *b, const u8 *s, const struct ipa_ipfltr_range_eq_16_type_v01 *e)
{
	b = w8(b, e->offset);
	b = w16(b, e->range_high);
	b = w16(b, e->range_low);
	return pad(b, s);
}

/* QMI filter actions to the action field of a hardware rule */
static u32 ipa_flt_action(u32 action)
{
	switch (action) {
	case 1:		/* SRC_NAT */
		return 1;
	case 2:		/* DST_NAT */
		return 2;
	case 4:		/* EXCEPTION */
		return 3;
	default:	/* ROUTING */
		return 0;
	}
}

/* One rule: the header word, then the equations in the order the hardware evaluates them */
static u8 *ipa_flt_gen_rule(u8 *b, const u8 *s, const struct ipa_filter_spec_type_v01 *spec)
{
	const struct ipa_filter_rule_type_v01 *r = &spec->filter_rule;
	u32 hdr = r->rule_eq_bitmap;
	int n;

	hdr |= ipa_flt_action(spec->filter_action) << 16;
	if (spec->is_routing_table_index_valid)
		hdr |= (spec->route_table_index & 0x1f) << 21;
	hdr |= BIT(26);		/* retain the QMAP header */
	b = w32(b, hdr);

	if (r->tos_eq_present)
		b = pad(w8(b, r->tos_eq), s);
	if (r->protocol_eq_present)
		b = pad(w8(b, r->protocol_eq), s);
	n = min_t(u8, r->num_offset_meq_32, 2);
	if (n > 0)
		b = meq32(b, s, &r->offset_meq_32[0]);
	if (n > 1)
		b = meq32(b, s, &r->offset_meq_32[1]);
	n = min_t(u8, r->num_ihl_offset_range_16, 2);
	if (n > 0)
		b = range16(b, s, &r->ihl_offset_range_16[0]);
	if (n > 1)
		b = range16(b, s, &r->ihl_offset_range_16[1]);
	if (r->ihl_offset_eq_16_present) {
		b = w8(b, r->ihl_offset_eq_16.offset);
		b = pad(w16(b, r->ihl_offset_eq_16.value), s);
	}
	if (r->ihl_offset_eq_32_present) {
		b = w8(b, r->ihl_offset_eq_32.offset);
		b = pad(w32(b, r->ihl_offset_eq_32.value), s);
	}
	n = min_t(u8, r->num_ihl_offset_meq_32, 2);
	if (n > 0)
		b = meq32(b, s, &r->ihl_offset_meq_32[0]);
	if (r->num_offset_meq_128 > 0)
		b = meq128(b, s, &r->offset_meq_128[0]);
	if (r->num_offset_meq_128 > 1)
		b = meq128(b, s, &r->offset_meq_128[1]);
	if (r->tc_eq_present)
		b = pad(w8(b, r->tc_eq), s);
	if (r->flow_eq_present)
		b = pad(w32(b, r->flow_eq), s);
	if (n > 1)
		b = meq32(b, s, &r->ihl_offset_meq_32[1]);
	if (r->metadata_meq32_present)
		b = meq32(b, s, &r->metadata_meq32);
	if (r->ipv4_frag_eq_present)
		b = pad(b, s);

	return b;
}

/*
 * This modem only ever sends IPv4 rules, and IPv6 packets that match no rule take the pipe's default route, back
 * to the AP: the IPv6-only IMS PDN never reaches the modem. Without IPv6 rules from the modem, add one catch-all
 * rule that sends IPv6 to the modem route table the IPv4 rules use; the retained QMAP header picks the PDN.
 */
static u8 *ipa_flt_gen_v6_default(u8 *b, const u8 *s, u32 route)
{
	b = w32(b, BIT(4) | (route & 0x1f) << 21 | BIT(26));	/* ihl_offset_range16[0], routing */
	b = w8(b, 0);						/* any L4 header: range 0..0xffff at offset 0 */
	b = w16(b, 0xffff);
	b = w16(b, 0);
	return pad(b, s);
}

int ipa_flt_install(struct device *dev, const struct ipa_install_fltr_rule_req_msg_v01 *req,
		    struct ipa_install_fltr_rule_resp_msg_v01 *rsp,
		    struct ipa_fltr_installed_notif_req_msg_v01 *notif)
{
	u32 num = req->filter_spec_list_valid ? req->filter_spec_list_len : 0;
	u8 *buf[2], *pos[2];
	u32 count[2] = { };
	u32 route = 2;
	int i, ret = 0;

	num = min_t(u32, num, QMI_IPA_MAX_FILTERS_V01);
	buf[0] = kzalloc(2 * (num + 1) * IPA_FLT_RULE_MAX_SZ, GFP_KERNEL);
	if (!buf[0])
		return -ENOMEM;
	buf[1] = buf[0] + (num + 1) * IPA_FLT_RULE_MAX_SZ;
	pos[0] = buf[0];
	pos[1] = buf[1];

	notif->source_pipe_index = EP_TX;
	notif->install_status = QMI_RESULT_SUCCESS_V01;
	notif->filter_index_list_len = num;
	rsp->filter_handle_list_valid = req->filter_spec_list_valid;
	rsp->filter_handle_list_len = num;

	for (i = 0; i < num; i++) {
		const struct ipa_filter_spec_type_v01 *spec = &req->filter_spec_list[i];
		int v6 = spec->ip_type == QMI_IPA_IP_TYPE_V6;

		dev_info(dev, "UL filter %u: IPv%d, action %u, route %d, mux %d, eq %04x\n",
			 spec->filter_spec_identifier, v6 ? 6 : 4, spec->filter_action,
			 spec->is_routing_table_index_valid ? spec->route_table_index : -1,
			 spec->is_mux_id_valid ? spec->mux_id : -1, spec->filter_rule.rule_eq_bitmap);

		pos[v6] = ipa_flt_gen_rule(pos[v6], buf[v6], spec);

		rsp->filter_handle_list[i].filter_spec_identifier = spec->filter_spec_identifier;
		rsp->filter_handle_list[i].filter_handle = IPA_FLT_HANDLE_START + i;
		notif->filter_index_list[i].filter_handle = IPA_FLT_HANDLE_START + i;
		notif->filter_index_list[i].filter_index = count[v6]++;
		if (!v6 && spec->filter_action == 0 && spec->is_routing_table_index_valid)
			route = spec->route_table_index;
	}

	if (num && !count[1]) {
		if (v6_route >= 0)
			route = v6_route;
		pos[1] = ipa_flt_gen_v6_default(pos[1], buf[1], route);
		count[1] = 1;
		dev_info(dev, "no IPv6 UL filter rules: IPv6 catch-all to route %u\n", route);
	}

	for (i = 0; i < 2 && !ret; i++) {
		/* The rule set ends with a zero word */
		if (count[i])
			pos[i] = w32(pos[i], 0);
		ret = ipa_set_ul_filter(dev, i, buf[i], count[i] ? pos[i] - buf[i] : 0);
	}

	kfree(buf[0]);
	return ret;
}
