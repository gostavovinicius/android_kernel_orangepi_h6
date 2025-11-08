/******************************************************************************
 *
 * Copyright(c) 2016 - 2017 Realtek Corporation.
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of version 2 of the GNU General Public License as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 *****************************************************************************/

#include "mp_precomp.h"

#if (BT_SUPPORT == 1 && COEX_SUPPORT == 1)

static u8 *trace_buf = &gl_btc_trace_buf[0];
static const u32 coex_ver_date = 20181031;
static const u32 coex_ver = 0x4;
static const u32 bt_desired_ver = 0x2;

static u8
rtw_btc_bt_rssi_state(struct btc_coexist *btc, u8 *pre_state, u8 rssi_thresh)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	const struct btc_chip_para *chip_para = btc->chip_para;
	s32	bt_rssi = 0;
	u8	bt_rssi_state = *pre_state, tol;

	bt_rssi = coex_sta->bt_rssi;
	tol = chip_para->rssi_tolerance;

	if (*pre_state == BTC_RSSI_STATE_LOW ||
	    *pre_state == BTC_RSSI_STATE_STAY_LOW) {
		if (bt_rssi >= (rssi_thresh + tol))
			bt_rssi_state = BTC_RSSI_STATE_HIGH;
		else
			bt_rssi_state = BTC_RSSI_STATE_STAY_LOW;
	} else {
		if (bt_rssi < rssi_thresh)
			bt_rssi_state = BTC_RSSI_STATE_LOW;
		else
			bt_rssi_state = BTC_RSSI_STATE_STAY_HIGH;
	}

	*pre_state = bt_rssi_state;

	return bt_rssi_state;
}

static u8
rtw_btc_wl_rssi_state(struct btc_coexist *btc, u8 *pre_state, u8 rssi_thresh)
{
	const struct btc_chip_para *chip_para = btc->chip_para;
	s32 wl_rssi = 0;
	u8 wl_rssi_state = *pre_state, tol;

	btc->btc_get(btc, BTC_GET_S4_WIFI_RSSI, &wl_rssi);
	tol = chip_para->rssi_tolerance;

	if (*pre_state == BTC_RSSI_STATE_LOW ||
	    *pre_state == BTC_RSSI_STATE_STAY_LOW) {
		if (wl_rssi >= (rssi_thresh + tol))
			wl_rssi_state = BTC_RSSI_STATE_HIGH;
		else
			wl_rssi_state = BTC_RSSI_STATE_STAY_LOW;
	} else {
		if (wl_rssi < rssi_thresh)
			wl_rssi_state = BTC_RSSI_STATE_LOW;
		else
			wl_rssi_state = BTC_RSSI_STATE_STAY_HIGH;
	}

	*pre_state = wl_rssi_state;

	return wl_rssi_state;
}

static void
rtw_btc_limited_tx(struct btc_coexist *btc, boolean force_exec,
		   boolean tx_limit_en,  boolean ampdu_limit_en)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	boolean wifi_under_b_mode = FALSE;

	/* Force Max Tx retry limit = 8*/
	if (!coex_sta->wl_tx_limit_en) {
		coex_sta->wl_0x430_backup = btc->btc_read_4byte(btc, 0x430);
		coex_sta->wl_0x434_backup = btc->btc_read_4byte(btc, 0x434);
		coex_sta->wl_0x42a_backup = btc->btc_read_2byte(btc, 0x42a);
	}

	if (!coex_sta->wl_ampdu_limit_en)
		coex_sta->wl_0x455_backup = btc->btc_read_1byte(btc, 0x455);

	if (!force_exec && tx_limit_en == coex_sta->wl_tx_limit_en &&
	    ampdu_limit_en == coex_sta->wl_ampdu_limit_en)
		return;

	coex_sta->wl_tx_limit_en = tx_limit_en;
	coex_sta->wl_ampdu_limit_en = ampdu_limit_en;

	if (tx_limit_en) {
		/* Set BT polluted packet on for Tx rate adaptive not
		 *including Tx retry break by PTA, 0x45c[19] =1
		 */
		btc->btc_write_1byte_bitmask(btc, 0x45e, 0x8, 0x1);

		/* Set queue life time to avoid can't reach tx retry limit
		 * if tx is always break by GNT_BT.
		 */
		btc->btc_write_1byte_bitmask(btc, 0x426, 0xf, 0xf);

		/* Max Tx retry limit = 8*/
		btc->btc_write_2byte(btc, 0x42a, 0x0808);

		btc->btc_get(btc, BTC_GET_BL_WIFI_UNDER_B_MODE,
			     &wifi_under_b_mode);

		/* Auto rate fallback step within 8 retry*/
		if (wifi_under_b_mode) {
			btc->btc_write_4byte(btc, 0x430, 0x1000000);
			btc->btc_write_4byte(btc, 0x434, 0x1010101);
		} else {
			btc->btc_write_4byte(btc, 0x430, 0x1000000);
			btc->btc_write_4byte(btc, 0x434, 0x4030201);
		}
	} else {
		/* Set BT polluted packet on for Tx rate adaptive not
		 *including Tx retry break by PTA, 0x45c[19] =1
		 */
		btc->btc_write_1byte_bitmask(btc, 0x45e, 0x8, 0x0);

		/* Set queue life time to avoid can't reach tx retry limit
		 * if tx is always break by GNT_BT.
		 */
		btc->btc_write_1byte_bitmask(btc, 0x426, 0xf, 0x0);

		/* Recovery Max Tx retry limit*/
		btc->btc_write_2byte(btc, 0x42a, coex_sta->wl_0x42a_backup);
		btc->btc_write_4byte(btc, 0x430, coex_sta->wl_0x430_backup);
		btc->btc_write_4byte(btc, 0x434, coex_sta->wl_0x434_backup);
	}

	if (ampdu_limit_en)
		btc->btc_write_1byte(btc, 0x455, 0x20);
	else
		btc->btc_write_1byte(btc, 0x455, coex_sta->wl_0x455_backup);
}

static void
rtw_btc_limited_rx(struct btc_coexist *btc, boolean force_exec,
		   boolean rej_ap_agg_pkt, boolean bt_ctrl_agg_buf_size,
		   u8 agg_buf_size)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	boolean reject_rx_agg = rej_ap_agg_pkt;
	boolean bt_ctrl_rx_agg_size = bt_ctrl_agg_buf_size;
	u8 rx_agg_size = agg_buf_size;

	if (!force_exec &&
	    bt_ctrl_agg_buf_size == coex_sta->wl_rxagg_limit_en &&
	    agg_buf_size == coex_sta->wl_rxagg_size)
		return;

	coex_sta->wl_rxagg_limit_en = bt_ctrl_agg_buf_size;
	coex_sta->wl_rxagg_size = agg_buf_size;

	/* ============================================ */
	/*	Rx Aggregation related setting */
	/* ============================================ */
	/*btc->btc_set(btc, BTC_SET_BL_TO_REJ_AP_AGG_PKT, &reject_rx_agg);*/
	/* decide BT control aggregation buf size or not */
	btc->btc_set(btc, BTC_SET_BL_BT_CTRL_AGG_SIZE, &bt_ctrl_rx_agg_size);
	/* aggregation buf size, only work when BT control Rx aggregation size*/
	btc->btc_set(btc, BTC_SET_U1_AGG_BUF_SIZE, &rx_agg_size);
	/* real update aggregation setting */
	btc->btc_set(btc, BTC_SET_ACT_AGGREGATE_CTRL, NULL);
}

static void
rtw_btc_low_penalty_ra(struct btc_coexist *btc, boolean force_exec,
		       boolean low_penalty_ra, u8 thres)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;

	if (!force_exec) {
		if (low_penalty_ra == coex_dm->cur_low_penalty_ra &&
		    thres == coex_sta->wl_ra_thres)
			return;
	}

	if (low_penalty_ra)
		btc->btc_phydm_modify_RA_PCR_threshold(btc, 0, thres);
	else
		btc->btc_phydm_modify_RA_PCR_threshold(btc, 0, 0);

	coex_dm->cur_low_penalty_ra = low_penalty_ra;
	coex_sta->wl_ra_thres = thres;
}

static void
rtw_btc_limited_wl(struct btc_coexist *btc)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_wifi_link_info_ext *link_info_ext = &btc->wifi_link_info_ext;

	if (link_info_ext->is_all_under_5g ||
	    link_info_ext->num_of_active_port == 0 ||
	    coex_dm->bt_status == BTC_BTSTATUS_NCON_IDLE) {
		rtw_btc_low_penalty_ra(btc, NM_EXCU, FALSE, 0);
		rtw_btc_limited_tx(btc, NM_EXCU, FALSE, FALSE);
		rtw_btc_limited_rx(btc, NM_EXCU, FALSE, TRUE, 64);
	} else if (coex_sta->coex_freerun) {
		rtw_btc_low_penalty_ra(btc, NM_EXCU, TRUE, 15);
		rtw_btc_limited_tx(btc, NM_EXCU, TRUE, FALSE);
		rtw_btc_limited_rx(btc, NM_EXCU, FALSE, TRUE, 64);
	} else if (link_info_ext->is_p2p_connected) {
		rtw_btc_low_penalty_ra(btc, NM_EXCU, TRUE, 30);
		rtw_btc_limited_tx(btc, NM_EXCU, TRUE, TRUE);
		rtw_btc_limited_rx(btc, NM_EXCU, FALSE, TRUE, 16);
	} else {
		rtw_btc_low_penalty_ra(btc, NM_EXCU, TRUE, 15);

		if (coex_sta->bt_hid_exist ||
		    coex_sta->bt_hid_pair_num > 0 ||
		    coex_sta->bt_sco_exist) {
			rtw_btc_limited_tx(btc, NM_EXCU, TRUE, TRUE);
			rtw_btc_limited_rx(btc, NM_EXCU, FALSE, TRUE, 16);
		} else {
			rtw_btc_limited_tx(btc, NM_EXCU, TRUE, FALSE);
			rtw_btc_limited_rx(btc, NM_EXCU, FALSE, TRUE, 64);
		}
	}
}

static void
rtw_btc_write_scbd(struct btc_coexist *btc, u16 bitpos, boolean state)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	u16 val = 0x2;

	val = val | coex_sta->score_board_WB;

	if (state)
		val = val | bitpos;
	else
		val = val & (~bitpos);

	if (val != coex_sta->score_board_WB) {
		coex_sta->score_board_WB = val;
		val = val | 0x8000;
		btc->btc_write_2byte(btc, 0xaa, val);

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], write scoreboard 0x%x\n", val);
	} else {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], %s: return for nochange\n", __func__);
	}

	BTC_TRACE(trace_buf);
}

static void
rtw_btc_read_scbd(struct btc_coexist *btc, u16 *score_board_val)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;

	*score_board_val = (btc->btc_read_2byte(btc, 0xaa)) & 0x7fff;
	coex_sta->score_board_BW = *score_board_val;
}

static void
rtw_btc_query_bt_info(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	u8 h2c_parameter[1] = {0};

	if (coex_sta->bt_disabled) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], No query BT info because BT is disabled!\n");
		BTC_TRACE(trace_buf);
		return;
	}

	h2c_parameter[0] |= BIT(0); /* trigger */

	btc->btc_fill_h2c(btc, 0x61, 1, h2c_parameter);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], WL query BT info!!\n");
	BTC_TRACE(trace_buf);
}

static void
rtw_btc_gnt_debug(struct btc_coexist *btc, boolean isenable)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	const struct btc_chip_para *chip_para = btc->chip_para;
	u8 i;

	if (coex_sta->gnt_debug_state == isenable)
		return;

	coex_sta->gnt_debug_state = isenable;

	if (!isenable) {
		btc->btc_write_1byte_bitmask(btc, 0x73, 0x8, 0x0);
		return;
	}

	/* GPIO mux procedure for GNT_BT/GNT_WL debug  */
	for (i = 0; i < chip_para->gnt_debug_num; i++)
		btc->btc_write_1byte_bitmask(btc,
					     chip_para->gnt_debug[i].addr,
					     chip_para->gnt_debug[i].bitmask,
					     chip_para->gnt_debug[i].val);
}

static void
rtw_btc_gnt_workaround(struct btc_coexist *btc, boolean force_exec, u8 mode)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_wifi_link_info_ext *link_info_ext = &btc->wifi_link_info_ext;
	u32 val = 0x40000;

	if (btc->chip_type != BTC_CHIP_RTL8822C)
		return;

	if (!force_exec) {
		if (coex_sta->gnt_workaround_state == coex_sta->wl_coex_mode)
			return;
	}

	coex_sta->gnt_workaround_state = coex_sta->wl_coex_mode;

	/* Because WL-S1 5G RF TRX mask affect by GNT_BT
	 * Set debug mode on: GNT_BT=0, GNT_WL=1, BT at BTG
	 */
	if (coex_sta->kt_ver == 0 &&
	    coex_sta->wl_coex_mode != BTC_WLINK_25GMPORT) {
		if (coex_sta->wl_coex_mode == BTC_WLINK_5G)
			val = 0x42021;
		btc->btc_set_rf_reg(btc, BTC_RF_B, 0x1, 0xfffff, val);
	}

	/* Because WL-S0 2G RF TRX can't masked by GNT_BT
	 * enable "WLS0 BB chage RF mode if GNT_BT = 1" for shared-antenna type
	 * disable:0x1860[3] = 1, enable:0x1860[3] = 0
	 *
	 * enable "DAC off if GNT_WL = 0" for non-shared-antenna
	 * disable 0x1c30[22] = 0,
	 * enable: 0x1c30[22] = 1, 0x1c38[12] = 0, 0x1c38[28] = 1
	 */

	/* disable WLS1 BB chage RF mode if GNT_BT
	 * since RF TRx mask can do it
	 */

	btc->btc_write_1byte_bitmask(btc, 0x4160, BIT(3), 1);

	/* disable WLS0 BB chage RF mode if WL 5G */
	if (coex_sta->wl_coex_mode == BTC_WLINK_5G ||
	    link_info_ext->is_all_under_5g) {
		btc->btc_write_1byte_bitmask(btc, 0x1860, BIT(3), 1);
		btc->btc_write_1byte_bitmask(btc, 0x1c32, BIT(6), 0);
	} else if (btc->board_info.btdm_ant_num == 2 ||
		   coex_sta->wl_coex_mode == BTC_WLINK_25GMPORT) {
		/* non-shared-antenna or MCC-2band */
		btc->btc_write_1byte_bitmask(btc, 0x1860, BIT(3), 1);
		btc->btc_write_1byte_bitmask(btc, 0x1c32, BIT(6), 1);
		btc->btc_write_1byte_bitmask(btc, 0x1c39, BIT(4), 0);
		btc->btc_write_1byte_bitmask(btc, 0x1c3b, BIT(4), 1);
	} else { /* shared-antenna */
		btc->btc_write_1byte_bitmask(btc, 0x1860, BIT(3), 0);
		btc->btc_write_1byte_bitmask(btc, 0x1c32, BIT(6), 0);
	}
}

static void
rtw_btc_monitor_bt_ctr(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	u32 reg_hp_txrx, reg_lp_txrx, reg_reset_cnt, u32tmp;
	u32 reg_hp_tx = 0, reg_hp_rx = 0, reg_lp_tx = 0, reg_lp_rx = 0;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;

	reg_hp_txrx = 0x770;
	reg_lp_txrx = 0x774;
	reg_reset_cnt = 0x76e;

	u32tmp = btc->btc_read_4byte(btc, reg_hp_txrx);
	reg_hp_tx = u32tmp & MASKLWORD;
	reg_hp_rx = (u32tmp & MASKHWORD) >> 16;

	u32tmp = btc->btc_read_4byte(btc, reg_lp_txrx);
	reg_lp_tx = u32tmp & MASKLWORD;
	reg_lp_rx = (u32tmp & MASKHWORD) >> 16;

	coex_sta->hi_pri_tx = reg_hp_tx;
	coex_sta->hi_pri_rx = reg_hp_rx;
	coex_sta->lo_pri_tx = reg_lp_tx;
	coex_sta->lo_pri_rx = reg_lp_rx;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], Hi-Pri Rx/Tx: %d/%d, Lo-Pri Rx/Tx: %d/%d\n",
		    reg_hp_rx, reg_hp_tx, reg_lp_rx, reg_lp_tx);
	BTC_TRACE(trace_buf);

	/* reset counter */
	btc->btc_write_1byte(btc, reg_reset_cnt, 0xc);

	if (coex_sta->lo_pri_tx > 1150 && !coex_sta->bt_inq_page)
		coex_sta->cnt_bt[BTC_CNT_BT_POPEVENT]++;

	if (coex_sta->tdma_bt_autoslot) {
		if (coex_sta->lo_pri_tx >= 1300 && coex_sta->lo_pri_rx <= 150) {
			if (coex_sta->cnt_wl[BTC_CNT_WL_AUTOSLOT_HANG] >= 2) {
				coex_sta->tdma_bt_autoslot_hang = TRUE;
				coex_sta->cnt_wl[BTC_CNT_WL_AUTOSLOT_HANG] = 2;
			} else {
				coex_sta->cnt_wl[BTC_CNT_WL_AUTOSLOT_HANG]++;
			}
		} else {
			if (coex_sta->cnt_wl[BTC_CNT_WL_AUTOSLOT_HANG] == 0) {
				coex_sta->tdma_bt_autoslot_hang = FALSE;
				coex_sta->cnt_wl[BTC_CNT_WL_AUTOSLOT_HANG] = 0;
			} else {
				coex_sta->cnt_wl[BTC_CNT_WL_AUTOSLOT_HANG]--;
			}
		}
	}

	if (coex_sta->bt_sco_exist) {
		if (coex_sta->hi_pri_tx >= 400 &&
		    coex_sta->hi_pri_rx >= 400)
			coex_sta->bt_esco_mode = FALSE;
		else
			coex_sta->bt_esco_mode = TRUE;
	}

	if (bt_link_info->hid_only) {
		if (coex_sta->lo_pri_tx > 100)
			coex_sta->bt_hid_lo_pri_tx_overhead = TRUE;
		else
			coex_sta->bt_hid_lo_pri_tx_overhead = FALSE;
	}
}

static void
rtw_btc_monitor_wl_ctr(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	const struct btc_chip_para *chip_para = btc->chip_para;
	u32 cnt_cck;
	u8 h2c_parameter[1] = {0}, i;

	/* update wl rssi periodically */
	for (i = 0; i < 4; i++)
		rtw_btc_wl_rssi_state(btc, &coex_dm->wl_rssi_state[i],
				      chip_para->wl_rssi_step[i]);

	/*send h2c to query WL FW dbg info  */
	if (coex_dm->cur_ps_tdma_on) {
		h2c_parameter[0] = 0x8;
		btc->btc_fill_h2c(btc, 0x69, 1, h2c_parameter);
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], query WL FW dbg info!!!\n");
		BTC_TRACE(trace_buf);
	}

	coex_sta->cnt_wl_crc[BTC_WLCRC_11BOK] =
		btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CRC32_OK_CCK);
	coex_sta->cnt_wl_crc[BTC_WLCRC_11GOK] =
	    btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CRC32_OK_LEGACY);
	coex_sta->cnt_wl_crc[BTC_WLCRC_11NOK] =
		btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CRC32_OK_HT);
	coex_sta->cnt_wl_crc[BTC_WLCRC_11VHTOK] =
		btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CRC32_OK_VHT);

	coex_sta->cnt_wl_crc[BTC_WLCRC_11BERR] =
	    btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CRC32_ERROR_CCK);
	coex_sta->cnt_wl_crc[BTC_WLCRC_11GERR] =
	  btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CRC32_ERROR_LEGACY);
	coex_sta->cnt_wl_crc[BTC_WLCRC_11NERR] =
	    btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CRC32_ERROR_HT);
	coex_sta->cnt_wl_crc[BTC_WLCRC_11VHTERR] =
	    btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CRC32_ERROR_VHT);

	/* CCK lock identification */
	if (coex_sta->wl_cck_lock)
		coex_sta->cnt_wl[BTC_CNT_WL_CCKLOCK]++;
	else if (coex_sta->cnt_wl[BTC_CNT_WL_CCKLOCK] != 0)
		coex_sta->cnt_wl[BTC_CNT_WL_CCKLOCK]--;

	if (coex_sta->cnt_wl[BTC_CNT_WL_CCKLOCK] >= 3) {
		coex_sta->cnt_wl[BTC_CNT_WL_CCKLOCK] = 3;
		coex_sta->wl_cck_lock_ever = TRUE;

		if (coex_sta->wl_iot_peer == BTC_IOT_PEER_ATHEROS)
			coex_sta->wl_cck_dead_lock_ap = TRUE;
	}

	/* WiFi environment noisy identification */
	cnt_cck = coex_sta->cnt_wl_crc[BTC_WLCRC_11BOK] +
		  coex_sta->cnt_wl_crc[BTC_WLCRC_11BERR];

	if (!coex_sta->wl_gl_busy && !coex_sta->wl_cck_lock) {
		if (cnt_cck > 250) {
			if (coex_sta->cnt_wl[BTC_CNT_WL_NOISY2] < 3)
				coex_sta->cnt_wl[BTC_CNT_WL_NOISY2]++;

			if (coex_sta->cnt_wl[BTC_CNT_WL_NOISY2] == 3) {
				coex_sta->cnt_wl[BTC_CNT_WL_NOISY0] = 0;
				coex_sta->cnt_wl[BTC_CNT_WL_NOISY1] = 0;
			}

		} else if (cnt_cck < 100) {
			if (coex_sta->cnt_wl[BTC_CNT_WL_NOISY0] < 3)
				coex_sta->cnt_wl[BTC_CNT_WL_NOISY0]++;

			if (coex_sta->cnt_wl[BTC_CNT_WL_NOISY0] == 3) {
				coex_sta->cnt_wl[BTC_CNT_WL_NOISY1] = 0;
				coex_sta->cnt_wl[BTC_CNT_WL_NOISY2] = 0;
			}
		} else {
			if (coex_sta->cnt_wl[BTC_CNT_WL_NOISY1] < 3)
				coex_sta->cnt_wl[BTC_CNT_WL_NOISY1]++;

			if (coex_sta->cnt_wl[BTC_CNT_WL_NOISY1] == 3) {
				coex_sta->cnt_wl[BTC_CNT_WL_NOISY0] = 0;
				coex_sta->cnt_wl[BTC_CNT_WL_NOISY2] = 0;
			}
		}

		if (coex_sta->cnt_wl[BTC_CNT_WL_NOISY2] == 3)
			coex_sta->wl_noisy_level = 2;
		else if (coex_sta->cnt_wl[BTC_CNT_WL_NOISY1] == 3)
			coex_sta->wl_noisy_level = 1;
		else
			coex_sta->wl_noisy_level = 0;
	}

	if (coex_sta->wl_gl_busy && coex_sta->wl_noisy_level == 0)
		coex_sta->wl_turbo =  TRUE;
	else
		coex_sta->wl_turbo =  FALSE;
}

static void
rtw_btc_monitor_bt_enable(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	boolean bt_active = TRUE, bt_disabled = FALSE;
	u16 u16tmp;

	/* Read BT on/off status from scoreboard[1],
	 * enable this only if BT patch support this feature
	 */
	rtw_btc_read_scbd(btc, &u16tmp);

	bt_active = u16tmp & BTC_SCBD_BT_ONOFF;

	if (bt_active) {
		coex_sta->cnt_bt[BTC_CNT_BT_DISABLE] = 0;
		bt_disabled = FALSE;
		btc->btc_set(btc, BTC_SET_BL_BT_DISABLE, &bt_disabled);
	} else {
		coex_sta->cnt_bt[BTC_CNT_BT_DISABLE]++;
		if (coex_sta->cnt_bt[BTC_CNT_BT_DISABLE] >= 2) {
			bt_disabled = TRUE;
			coex_sta->cnt_bt[BTC_CNT_BT_DISABLE] = 2;
		}
		btc->btc_set(btc, BTC_SET_BL_BT_DISABLE, &bt_disabled);
	}

	if (coex_sta->bt_disabled != bt_disabled) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT is from %s to %s!!\n",
			    (coex_sta->bt_disabled ? "disabled" : "enabled"),
			    (bt_disabled ? "disabled" : "enabled"));
		BTC_TRACE(trace_buf);
		coex_sta->bt_disabled = bt_disabled;

		/*for win10 BT disable->enable trigger wifi scan issue   */
		if (!coex_sta->bt_disabled) {
			coex_sta->bt_reenable = TRUE;
			coex_sta->cnt_bt[BTC_CNT_BT_REENABLE] = 15;
		} else {
			coex_sta->bt_reenable = FALSE;
			coex_sta->cnt_bt[BTC_CNT_BT_REENABLE] = 0;
		}
	}
}

static boolean
rtw_btc_moniter_wlbt_status(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	struct btc_wifi_link_info_ext *link_info_ext = &btc->wifi_link_info_ext;
	struct btc_wifi_link_info *link_info = &btc->wifi_link_info;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	boolean wl_busy = FALSE, under_4way = FALSE, rf4ce_en = FALSE;
	boolean wl_connected = FALSE, plus_bt = FALSE;

	btc->btc_get(btc, BTC_GET_BL_WIFI_CONNECTED, &wl_connected);
	btc->btc_get(btc, BTC_GET_BL_WIFI_BUSY, &wl_busy);
	btc->btc_get(btc, BTC_GET_BL_WIFI_4_WAY_PROGRESS, &under_4way);
	btc->btc_get(btc, BTC_GET_BL_RF4CE_CONNECTED, &rf4ce_en);

	if (wl_busy) {
		coex_sta->wl_gl_busy = TRUE;
		coex_sta->cnt_wl[BTC_CNT_WL_STAYBUSY] = 6;
	} else {
		if (coex_sta->wl_gl_busy &&
		    coex_sta->cnt_wl[BTC_CNT_WL_STAYBUSY] > 0)
			coex_sta->cnt_wl[BTC_CNT_WL_STAYBUSY]--;

		if (coex_sta->cnt_wl[BTC_CNT_WL_STAYBUSY] == 0)
			coex_sta->wl_gl_busy = FALSE;
	}

	if (coex_sta->bt_disabled != coex_sta->bt_disabled_pre) {
		coex_sta->bt_disabled_pre = coex_sta->bt_disabled;

		if (coex_sta->bt_disabled)
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], BT is disabled !!\n");
		else
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], BT is enabled !!\n");

		BTC_TRACE(trace_buf);

		coex_sta->bt_supported_feature = 0;
		coex_sta->bt_supported_version = 0;
		coex_sta->bt_ble_scan_type = 0;
		coex_sta->bt_ble_scan_para[0] = 0;
		coex_sta->bt_ble_scan_para[1] = 0;
		coex_sta->bt_ble_scan_para[2] = 0;
		coex_sta->bt_reg_vendor_ac = 0xffff;
		coex_sta->bt_reg_vendor_ae = 0xffff;
		coex_sta->bt_a2dp_vendor_id = 0;
		coex_sta->bt_a2dp_device_name = 0;
		coex_dm->cur_bt_lna_lvl = 0;
		return TRUE;
	}

	if (link_info_ext->num_of_active_port !=
			coex_sta->cnt_wl[BTC_CNT_WL_ACTIVEPORT]) {

		coex_sta->cnt_wl[BTC_CNT_WL_ACTIVEPORT] =
			link_info_ext->num_of_active_port;

		if (link_info_ext->is_p2p_connected &&
		    bt_link_info->bt_link_exist)
			plus_bt = TRUE;

		btc->btc_set(btc, BTC_SET_BL_MIRACAST_PLUS_BT, &plus_bt);
		return TRUE;
	}

	if (link_info->link_mode != coex_sta->wl_link_mode) {
		coex_sta->wl_link_mode = link_info->link_mode;
		return TRUE;
	}

	if (rf4ce_en != coex_sta->rf4ce_en) {
		coex_sta->rf4ce_en = rf4ce_en;

		if (rf4ce_en)
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], rf4ce is enabled !!\n");
		else
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], rf4ce is disabled !!\n");

		BTC_TRACE(trace_buf);
		return TRUE;
	}

	if (wl_connected) {
		if (coex_sta->wl_gl_busy != coex_sta->wl_gl_busy_pre) {
			coex_sta->wl_gl_busy_pre = coex_sta->wl_gl_busy;
			return TRUE;
		}

		if (under_4way != coex_sta->wl_under_4way) {
			coex_sta->wl_under_4way = under_4way;
			return TRUE;
		}

		if (coex_sta->wl_noisy_level != coex_sta->wl_noisy_level_pre) {
			coex_sta->wl_noisy_level_pre = coex_sta->wl_noisy_level;
			return TRUE;
		}
	}

	if (!coex_sta->bt_disabled) {
		if (coex_sta->bt_acl_busy != coex_sta->bt_acl_busy_pre) {
			coex_sta->bt_acl_busy_pre = coex_sta->bt_acl_busy;
			return TRUE;
		}

		if (coex_sta->bt_hid_slot != coex_sta->bt_hid_slot_pre) {
			coex_sta->bt_hid_slot_pre = coex_sta->bt_hid_slot;
			return TRUE;
		}

		if (bt_link_info->slave_role != coex_sta->bt_slave) {
			coex_sta->bt_slave = bt_link_info->slave_role;
			return TRUE;
		}

		if (coex_sta->bt_hid_lo_pri_tx_overhead_pre !=
		    coex_sta->bt_hid_lo_pri_tx_overhead) {
			coex_sta->bt_hid_lo_pri_tx_overhead_pre =
				coex_sta->bt_hid_lo_pri_tx_overhead;
			return TRUE;
		}

		if (coex_sta->bt_setup_link_pre != coex_sta->bt_setup_link) {
			coex_sta->bt_setup_link_pre = coex_sta->bt_setup_link;
			return TRUE;
		}
	}

	return FALSE;
}

static void
rtw_btc_update_wl_link_info(struct btc_coexist *btc,
			    u8 reason)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_wifi_link_info_ext *link_info_ext = &btc->wifi_link_info_ext;
	struct btc_wifi_link_info link_info;
	u8 wifi_central_chnl = 0, num_of_wifi_link = 0;
	boolean isunder5G = FALSE, ismcc25g = FALSE, isp2pconnected = FALSE;
	u32 wifi_link_status = 0;

	btc->btc_get(btc, BTC_GET_U4_WIFI_LINK_STATUS, &wifi_link_status);
	link_info_ext->port_connect_status = wifi_link_status & 0xffff;

	btc->btc_get(btc, BTC_GET_BL_WIFI_LINK_INFO, &link_info);
	btc->wifi_link_info = link_info;

	btc->btc_get(btc, BTC_GET_U1_WIFI_CENTRAL_CHNL, &wifi_central_chnl);
	coex_sta->wl_center_ch = wifi_central_chnl;

	/* Check scan/connect/special-pkt action first  */
	switch (reason) {
	case BTC_RSN_5GSCANSTART:
	case BTC_RSN_5GSWITCHBAND:
	case BTC_RSN_5GCONSTART:

		isunder5G = TRUE;
		break;
	case BTC_RSN_2GSCANSTART:
	case BTC_RSN_2GSWITCHBAND:
	case BTC_RSN_2GCONSTART:

		isunder5G = FALSE;
		break;
	case BTC_RSN_2GCONFINISH:
	case BTC_RSN_5GCONFINISH:
	case BTC_RSN_2GMEDIA:
	case BTC_RSN_5GMEDIA:
	case BTC_RSN_BTINFO:
	case BTC_RSN_PERIODICAL:
	case BTC_RSN_2GSPECIALPKT:
	case BTC_RSN_5GSPECIALPKT:
	default:
		switch (link_info.link_mode) {
		case BTC_LINK_5G_MCC_GO_STA:
		case BTC_LINK_5G_MCC_GC_STA:
		case BTC_LINK_5G_SCC_GO_STA:
		case BTC_LINK_5G_SCC_GC_STA:

			isunder5G = TRUE;
			break;
		case BTC_LINK_2G_MCC_GO_STA:
		case BTC_LINK_2G_MCC_GC_STA:
		case BTC_LINK_2G_SCC_GO_STA:
		case BTC_LINK_2G_SCC_GC_STA:

			isunder5G = FALSE;
			break;
		case BTC_LINK_25G_MCC_GO_STA:
		case BTC_LINK_25G_MCC_GC_STA:

			isunder5G = FALSE;
			ismcc25g = TRUE;
			break;
		case BTC_LINK_ONLY_STA:
			if (link_info.sta_center_channel > 14)
				isunder5G = TRUE;
			else
				isunder5G = FALSE;
			break;
		case BTC_LINK_ONLY_GO:
		case BTC_LINK_ONLY_GC:
		case BTC_LINK_ONLY_AP:
		default:
			if (link_info.p2p_center_channel > 14)
				isunder5G = TRUE;
			else
				isunder5G = FALSE;

			break;
		}
		break;
	}

	link_info_ext->is_all_under_5g = isunder5G;
	link_info_ext->is_mcc_25g = ismcc25g;

	if (wifi_link_status & WIFI_STA_CONNECTED)
		num_of_wifi_link++;

	if (wifi_link_status & WIFI_AP_CONNECTED)
		num_of_wifi_link++;

	if (wifi_link_status & WIFI_P2P_GO_CONNECTED) {
		num_of_wifi_link++;
		isp2pconnected = TRUE;
	}

	if (wifi_link_status & WIFI_P2P_GC_CONNECTED) {
		num_of_wifi_link++;
		isp2pconnected = TRUE;
	}

	link_info_ext->num_of_active_port = num_of_wifi_link;
	link_info_ext->is_p2p_connected = isp2pconnected;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], wifi_link_info: link_mode=%d, STA_Ch=%d, P2P_Ch=%d, AnyClient_Join_Go=%d !\n",
		    link_info.link_mode,
		    link_info.sta_center_channel,
		    link_info.p2p_center_channel,
		    link_info.bany_client_join_go);
	BTC_TRACE(trace_buf);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], wifi_link_info: center_ch=%d, is_all_under_5g=%d, is_mcc_25g=%d!\n",
		    coex_sta->wl_center_ch,
		    link_info_ext->is_all_under_5g,
		    link_info_ext->is_mcc_25g);
	BTC_TRACE(trace_buf);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], wifi_link_info: port_connect_status=0x%x, active_port_cnt=%d, P2P_Connect=%d!\n",
		    link_info_ext->port_connect_status,
		    link_info_ext->num_of_active_port,
		    link_info_ext->is_p2p_connected);
	BTC_TRACE(trace_buf);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], Update reason = %s\n",
		    run_reason_string[reason]);
	BTC_TRACE(trace_buf);
}

static void
rtw_btc_update_bt_link_info(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	const struct btc_chip_para *chip_para = btc->chip_para;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	boolean bt_busy = FALSE, increase_scan_dev_num = FALSE;
	u32 val = 0;
	u8 i;

	/* update wl/bt rssi by btinfo */
	for (i = 0; i < 4; i++)
		rtw_btc_bt_rssi_state(btc, &coex_dm->bt_rssi_state[i],
				      chip_para->bt_rssi_step[i]);

	for (i = 0; i < 4; i++)
		rtw_btc_wl_rssi_state(btc, &coex_dm->wl_rssi_state[i],
				      chip_para->wl_rssi_step[i]);

	if (coex_sta->bt_ble_scan_en &&
	    coex_sta->cnt_bt[BTC_CNT_BT_INFOUPDATE] % 3 == 0) {
		u32 *p = NULL;

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT ext info bit4 check, query BLE Scan type!!\n");
		BTC_TRACE(trace_buf);
		coex_sta->bt_ble_scan_type =
			btc->btc_get_ble_scan_type_from_bt(btc);

		if ((coex_sta->bt_ble_scan_type & 0x1) == 0x1) {
			coex_sta->bt_init_scan = TRUE;
			p = &coex_sta->bt_ble_scan_para[0];
			*p = btc->btc_get_ble_scan_para_from_bt(btc, 0x1);
		} else {
			coex_sta->bt_init_scan = FALSE;
		}

		if ((coex_sta->bt_ble_scan_type & 0x2) == 0x2) {
			p = &coex_sta->bt_ble_scan_para[1];
			*p = btc->btc_get_ble_scan_para_from_bt(btc, 0x2);
		}

		if ((coex_sta->bt_ble_scan_type & 0x4) == 0x4) {
			p = &coex_sta->bt_ble_scan_para[2];
			*p = btc->btc_get_ble_scan_para_from_bt(btc, 0x4);
		}
	}

	coex_sta->bt_profile_num = 0;

	/* set link exist status */
	if (!(coex_sta->bt_info_lb2 & BTC_INFO_CONNECTION)) {
		coex_sta->bt_link_exist = FALSE;
		coex_sta->bt_pan_exist = FALSE;
		coex_sta->bt_a2dp_exist = FALSE;
		coex_sta->bt_hid_exist = FALSE;
		coex_sta->bt_sco_exist = FALSE;
		coex_sta->bt_msft_mr_exist = FALSE;
	} else { /* connection exists */
		coex_sta->bt_link_exist = TRUE;
		if (coex_sta->bt_info_lb2 & BTC_INFO_FTP) {
			coex_sta->bt_pan_exist = TRUE;
			coex_sta->bt_profile_num++;
		} else {
			coex_sta->bt_pan_exist = FALSE;
		}

		if (coex_sta->bt_info_lb2 & BTC_INFO_A2DP) {
			coex_sta->bt_a2dp_exist = TRUE;
			coex_sta->bt_profile_num++;
		} else {
			coex_sta->bt_a2dp_exist = FALSE;
		}

		if (coex_sta->bt_info_lb2 & BTC_INFO_HID) {
			coex_sta->bt_hid_exist = TRUE;
			coex_sta->bt_profile_num++;
		} else {
			coex_sta->bt_hid_exist = FALSE;
		}

		if (coex_sta->bt_info_lb2 & BTC_INFO_SCO_ESCO) {
			coex_sta->bt_sco_exist = TRUE;
			coex_sta->bt_profile_num++;
		} else {
			coex_sta->bt_sco_exist = FALSE;
		}

		if (coex_sta->bt_hid_slot == 0 &&
		    coex_sta->bt_hid_pair_num > 0 &&
		    coex_sta->lo_pri_tx > 1000 &&
		    coex_sta->lo_pri_rx > 1000 &&
		    !coex_sta->bt_inq_page)
			coex_sta->bt_msft_mr_exist = TRUE;
		else
			coex_sta->bt_msft_mr_exist = FALSE;
	}

	bt_link_info->bt_link_exist = coex_sta->bt_link_exist;
	bt_link_info->sco_exist = coex_sta->bt_sco_exist;
	bt_link_info->a2dp_exist = coex_sta->bt_a2dp_exist;
	bt_link_info->pan_exist = coex_sta->bt_pan_exist;
	bt_link_info->hid_exist = coex_sta->bt_hid_exist;
	bt_link_info->acl_busy = coex_sta->bt_acl_busy;

	/* check if Sco only */
	if (bt_link_info->sco_exist && !bt_link_info->a2dp_exist &&
	    !bt_link_info->pan_exist && !bt_link_info->hid_exist)
		bt_link_info->sco_only = TRUE;
	else
		bt_link_info->sco_only = FALSE;

	/* check if A2dp only */
	if (!bt_link_info->sco_exist && bt_link_info->a2dp_exist &&
	    !bt_link_info->pan_exist && !bt_link_info->hid_exist)
		bt_link_info->a2dp_only = TRUE;
	else
		bt_link_info->a2dp_only = FALSE;

	/* check if Pan only */
	if (!bt_link_info->sco_exist && !bt_link_info->a2dp_exist &&
	    bt_link_info->pan_exist && !bt_link_info->hid_exist)
		bt_link_info->pan_only = TRUE;
	else
		bt_link_info->pan_only = FALSE;

	/* check if Hid only */
	if (!bt_link_info->sco_exist && !bt_link_info->a2dp_exist &&
	    !bt_link_info->pan_exist && bt_link_info->hid_exist)
		bt_link_info->hid_only = TRUE;
	else
		bt_link_info->hid_only = FALSE;

	if (coex_sta->bt_info_lb2 & BTC_INFO_INQ_PAGE) {
		coex_dm->bt_status = BTC_BTSTATUS_INQ_PAGE;
	} else if (!(coex_sta->bt_info_lb2 & BTC_INFO_CONNECTION)) {
		coex_dm->bt_status = BTC_BTSTATUS_NCON_IDLE;
	} else if (coex_sta->bt_info_lb2 == BTC_INFO_CONNECTION) {
		if (coex_sta->bt_msft_mr_exist) {
			coex_dm->bt_status = BTC_BTSTATUS_ACL_BUSY;
		} else {
			coex_dm->bt_status = BTC_BTSTATUS_CON_IDLE;
		}
	} else if (((coex_sta->bt_info_lb2 & BTC_INFO_SCO_ESCO) ||
		   (coex_sta->bt_info_lb2 & BTC_INFO_SCO_BUSY)) &&
		   (coex_sta->bt_info_lb2 & BTC_INFO_ACL_BUSY)) {
		coex_dm->bt_status = BTC_BTSTATUS_ACL_SCO_BUSY;
	} else if ((coex_sta->bt_info_lb2 & BTC_INFO_SCO_ESCO) ||
		   (coex_sta->bt_info_lb2 & BTC_INFO_SCO_BUSY)) {
		coex_dm->bt_status = BTC_BTSTATUS_SCO_BUSY;
	} else if (coex_sta->bt_info_lb2 & BTC_INFO_ACL_BUSY) {
		coex_dm->bt_status = BTC_BTSTATUS_ACL_BUSY;
	} else {
		coex_dm->bt_status = BTC_BTSTATUS_MAX;
	}

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE, "[BTCoex], %s(), %s!!!\n",
		    __func__, bt_status_string[coex_dm->bt_status]);

	BTC_TRACE(trace_buf);

	if (coex_dm->bt_status == BTC_BTSTATUS_ACL_BUSY ||
	    coex_dm->bt_status == BTC_BTSTATUS_SCO_BUSY ||
	    coex_dm->bt_status == BTC_BTSTATUS_ACL_SCO_BUSY) {
		bt_busy = TRUE;
		increase_scan_dev_num = TRUE;
	} else {
		bt_busy = FALSE;
		increase_scan_dev_num = FALSE;
	}

	btc->btc_set(btc, BTC_SET_BL_BT_TRAFFIC_BUSY, &bt_busy);
	btc->btc_set(btc, BTC_SET_BL_INC_SCAN_DEV_NUM, &increase_scan_dev_num);

	if (bt_link_info->a2dp_exist &&
	    coex_sta->bt_profile_num != coex_sta->bt_profile_num_pre) {

		if (coex_sta->bt_a2dp_vendor_id == 0 &&
		    coex_sta->bt_a2dp_device_name == 0) {
			btc->btc_get(btc, BTC_GET_U4_BT_DEVICE_INFO, &val);

			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], BtInfoNotify(), get BT DEVICE_INFO = %x\n",
				    val);
			BTC_TRACE(trace_buf);

			coex_sta->bt_a2dp_vendor_id = (u8)(val & 0xff);
			coex_sta->bt_a2dp_device_name = (val & 0xffffff00) >> 8;
		}
	}

	coex_sta->bt_profile_num_pre = coex_sta->bt_profile_num;
	coex_sta->cnt_bt[BTC_CNT_BT_INFOUPDATE]++;
}

static void
rtw_btc_update_wl_ch_info(struct btc_coexist *btc, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	const struct btc_chip_para *chip_para = btc->chip_para;
	struct btc_wifi_link_info_ext *link_info_ext = &btc->wifi_link_info_ext;
	struct btc_wifi_link_info *link_info = &btc->wifi_link_info;
	u8 h2c_para[3] = {0}, i, wl_center_ch = 0;

	if (btc->manual_control)
		return;

	btc->btc_get(btc, BTC_GET_U4_WIFI_BW, &coex_sta->wl_bw);

	if (btc->stop_coex_dm || coex_sta->wl_rf_state_off) {
		wl_center_ch = 0;
	} else if (type != BTC_MEDIA_DISCONNECT ||
		   (type == BTC_MEDIA_DISCONNECT &&
		    link_info_ext->num_of_active_port > 0)) {
		if (link_info_ext->num_of_active_port == 1) {
			if (link_info_ext->is_p2p_connected)
				wl_center_ch = link_info->p2p_center_channel;
			else
				wl_center_ch = link_info->sta_center_channel;
		} else { /* port > 2 */
			if (link_info->p2p_center_channel > 14 &&
			    link_info->sta_center_channel > 14)
				wl_center_ch = link_info->p2p_center_channel;
			else if (link_info->p2p_center_channel <= 14)
				wl_center_ch = link_info->p2p_center_channel;
			else if (link_info->sta_center_channel <= 14)
				wl_center_ch = link_info->sta_center_channel;
		}
	}

	if (wl_center_ch == 0) {
		h2c_para[0] = 0;
		h2c_para[1] = 0;
		h2c_para[2] = 0;
	} else if (wl_center_ch <= 14) {
		h2c_para[0] = 0x1;
		h2c_para[1] = wl_center_ch;

		if (coex_sta->wl_bw == BTC_WIFI_BW_HT40)
			h2c_para[2] = chip_para->bt_afh_span_bw40;
		else
			h2c_para[2] = chip_para->bt_afh_span_bw20;
	} else if (chip_para->afh_5g_num > 1) { /* for 5G  */
		for (i = 0; i < chip_para->afh_5g_num; i++) {
			if (wl_center_ch == chip_para->afh_5g[i].wl_5g_ch) {
				h2c_para[0] = 0x3;
				h2c_para[1] = chip_para->afh_5g[i].bt_skip_ch;
				h2c_para[2] = chip_para->afh_5g[i].bt_skip_span;
				break;
			}
		}
	}

	coex_dm->wl_chnl_info[0] = h2c_para[0];
	coex_dm->wl_chnl_info[1] = h2c_para[1];
	coex_dm->wl_chnl_info[2] = h2c_para[2];

	btc->btc_fill_h2c(btc, 0x66, 3, h2c_para);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], para[0:2] = 0x%x 0x%x 0x%x\n", h2c_para[0],
		    h2c_para[1], h2c_para[2]);
	BTC_TRACE(trace_buf);
}

#if 1
static void
rtw_btc_set_wl_tx_power(struct btc_coexist *btc,
			boolean force_exec, u8 wl_pwr_dec_lvl)
{
	const struct btc_chip_para *chip_para = btc->chip_para;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 i, pwr;
	u32 reg_addr;


	if (!force_exec && wl_pwr_dec_lvl == coex_dm->cur_wl_pwr_lvl)
		return;

	if (wl_pwr_dec_lvl >= chip_para->wl_tx_power_num)
		return;

	coex_dm->cur_wl_pwr_lvl = wl_pwr_dec_lvl;
	if (btc->chip_type == BTC_CHIP_RTL8822B) {
		pwr = chip_para->wl_tx_power[wl_pwr_dec_lvl];

		for (i = 0; i < chip_para->wl_tx_power_addr_num; i++) {
			reg_addr = chip_para->wl_tx_power_addr[i];
			btc->btc_write_1byte_bitmask(btc, reg_addr, 0xff, pwr);
		}
	} else {
		btc->btc_reduce_wl_tx_power(btc, wl_pwr_dec_lvl);

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], %s(), wl_tx_power = %d\n",
			    __func__, wl_pwr_dec_lvl);
		BTC_TRACE(trace_buf);
	}
}

#endif

static void
rtw_btc_set_bt_tx_power(struct btc_coexist *btc,
			boolean force_exec, u8 bt_pwr_dec_lvl)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 h2c_para[1] = {0};

	if (!force_exec && bt_pwr_dec_lvl == coex_dm->cur_bt_pwr_lvl)
		return;

	h2c_para[0] = 0 - bt_pwr_dec_lvl;

	btc->btc_fill_h2c(btc, 0x62, 1, h2c_para);

	coex_dm->cur_bt_pwr_lvl = bt_pwr_dec_lvl;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], %s(), bt_tx_power = 0x%x, level = %d\n",
		    __func__, h2c_para[0], bt_pwr_dec_lvl);
	BTC_TRACE(trace_buf);
}

static void
rtw_btc_set_wl_rx_gain(struct btc_coexist *btc, boolean force_exec,
		       boolean low_gain_en)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	const struct btc_chip_para *chip_para = btc->chip_para;
	u8 i;

	if (!force_exec && low_gain_en == coex_dm->cur_wl_rx_low_gain_en)
		return;

#if 0
	if (low_gain_en) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BB Agc Table On!\n");
		BTC_TRACE(trace_buf);

		for (i = 0; i < chip_para->wl_rx_low_gain_on_num; i++)
			btc->btc_write_4byte(btc, chip_para->addr_wl_rx_gain,
					     chip_para->wl_rx_low_gain_on[i]);
	} else {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BB Agc Table Off!\n");
		BTC_TRACE(trace_buf);

		for (i = 0; i < chip_para->wl_rx_low_gain_off_num; i++)
			btc->btc_write_4byte(btc, chip_para->addr_wl_rx_gain,
					     chip_para->wl_rx_low_gain_off[i]);
	}
#endif
	coex_dm->cur_wl_rx_low_gain_en = low_gain_en;
}

static void
rtw_btc_set_bt_rx_gain(struct btc_coexist *btc, boolean force_exec,
		       u8 bt_lnl_lvl)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;

	if (!force_exec && bt_lnl_lvl == coex_dm->cur_bt_lna_lvl)
		return;

	if (bt_lnl_lvl < 7) {
		btc->btc_set(btc, BTC_SET_BL_BT_LNA_CONSTRAIN_LEVEL, &bt_lnl_lvl);		
		/* use scoreboard[4] to notify BT Rx gain table change */
		rtw_btc_write_scbd(btc, BTC_SCBD_RXGAIN, TRUE);
	} else {
		rtw_btc_write_scbd(btc, BTC_SCBD_RXGAIN, FALSE);
	}

	coex_dm->cur_bt_lna_lvl = bt_lnl_lvl;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], %s(), bt_rx_LNA_level = %d\n",
		    __func__, bt_lnl_lvl);
	BTC_TRACE(trace_buf);
}

static u32
rtw_btc_wait_indirect_reg_ready(struct btc_coexist *btc)
{
	u32 delay_count = 0;

	/* wait for ready bit before access 0x1700 */
	while (1) {
		if ((btc->btc_read_1byte(btc, 0x1703) & BIT(5)) == 0) {
			delay_ms(10);
			if (++delay_count >= 10)
				break;
		} else {
			break;
		}
	}

	return delay_count;
}

static u32
rtw_btc_read_indirect_reg(struct btc_coexist *btc, u16 reg_addr)
{
	u32 delay_count = 0;

	/* wait for ready bit before access 0x1700 */
	rtw_btc_wait_indirect_reg_ready(btc);

	btc->btc_write_4byte(btc, 0x1700, 0x800F0000 | reg_addr);

	return btc->btc_read_4byte(btc, 0x1708); /* get read data */
}

static void
rtw_btc_write_indirect_reg(struct btc_coexist *btc, u16 reg_addr, u32 bit_mask,
			   u32 reg_value)
{
	u32 val, i = 0, bitpos = 0, delay_count = 0;

	if (bit_mask == 0x0)
		return;

	if (bit_mask == 0xffffffff) {
		/* wait for ready bit before access 0x1700 */
		rtw_btc_wait_indirect_reg_ready(btc);

		/* put write data */
		btc->btc_write_4byte(btc, 0x1704, reg_value);

		btc->btc_write_4byte(btc, 0x1700, 0xc00F0000 | reg_addr);
	} else {
		for (i = 0; i <= 31; i++) {
			if (((bit_mask >> i) & 0x1) == 0x1) {
				bitpos = i;
				break;
			}
		}

		/* read back register value before write */
		val = rtw_btc_read_indirect_reg(btc, reg_addr);
		val = (val & (~bit_mask)) | (reg_value << bitpos);

		/* wait for ready bit before access 0x1700 */
		rtw_btc_wait_indirect_reg_ready(btc);

		btc->btc_write_4byte(btc, 0x1704, val); /* put write data */
		btc->btc_write_4byte(btc, 0x1700, 0xc00F0000 | reg_addr);
	}
}

static void
rtw_btc_ltecoex_enable(struct btc_coexist *btc, boolean enable)
{
	u8 val;

	val = (enable) ? 1 : 0;
	/* 0x38[7] */
	rtw_btc_write_indirect_reg(btc, 0x38, 0x80, val);
}

static void
rtw_btc_ltecoex_table(struct btc_coexist *btc, u8 table_type, u16 table_val)
{
	u16 reg_addr;

	switch (table_type) {
	case BTC_CTT_WL_VS_LTE:
		reg_addr = 0xa0;
		break;
	case BTC_CTT_BT_VS_LTE:
		reg_addr = 0xa4;
		break;
	default:
		return;
	}

	/* 0xa0[15:0] or 0xa4[15:0] */
	rtw_btc_write_indirect_reg(btc, reg_addr, 0xffff, table_val);
}

static void
rtw_btc_coex_ctrl_owner(struct btc_coexist *btc, boolean wifi_control)
{
	u8 val;

	val = (wifi_control) ? 1 : 0;
	/* 0x70[26] */
	btc->btc_write_1byte_bitmask(btc, 0x73, 0x4, val);
}

static void
rtw_btc_set_gnt_bt(struct btc_coexist *btc, u8 control_block, u8 sw_control,
		   u8 state)
{
	u32 val = 0;

	state = state & 0x1;
	val = (sw_control) ? ((state << 1) | 0x1) : 0;

	switch (control_block) {
	case BTC_GNT_BLOCK_RFC_BB:
	default:
		/* 0x38[15:14] */
		rtw_btc_write_indirect_reg(btc, 0x38, 0xc000, val);
		/* 0x38[11:10] */
		rtw_btc_write_indirect_reg(btc, 0x38, 0x0c00, val);
		break;
	case BTC_GNT_BLOCK_RFC:
		/* 0x38[15:14] */
		rtw_btc_write_indirect_reg(btc, 0x38, 0xc000, val);
		break;
	case BTC_GNT_BLOCK_BB:
		/* 0x38[11:10] */
		rtw_btc_write_indirect_reg(btc, 0x38, 0x0c00, val);
		break;
	}
}

static void
rtw_btc_set_gnt_wl(struct btc_coexist *btc, u8 control_block, u8 sw_control,
		   u8 state)
{
	u32 val = 0;

	state = state & 0x1;
	val = (sw_control) ? ((state << 1) | 0x1) : 0;

	switch (control_block) {
	case BTC_GNT_BLOCK_RFC_BB:
	default:
		/* 0x38[13:12] */
		rtw_btc_write_indirect_reg(btc, 0x38, 0x3000, val);
		/* 0x38[9:8] */
		rtw_btc_write_indirect_reg(btc, 0x38, 0x0300, val);
		break;
	case BTC_GNT_BLOCK_RFC:
		/* 0x38[13:12] */
		rtw_btc_write_indirect_reg(btc, 0x38, 0x3000, val);
		break;
	case BTC_GNT_BLOCK_BB:
		/* 0x38[9:8] */
		rtw_btc_write_indirect_reg(btc, 0x38, 0x0300, val);
		break;
	}
}

static void
rtw_btc_mimo_ps(struct btc_coexist *btc, boolean force_exec,
		u8 state)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;

	if (!force_exec && state == coex_sta->wl_mimo_ps)
		return;

	coex_sta->wl_mimo_ps = state;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], %s(), state = %d\n", __func__, state);
	BTC_TRACE(trace_buf);

	btc->btc_set(btc, BTC_SET_MIMO_PS_MODE, &state);
}

static void
rtw_btc_set_toggle_table(struct btc_coexist *btc,
			 boolean force_exec, u8 interval,
			 u8 reg6c4_b0, u8 reg6c4_b1,
			 u8 reg6c4_b2, u8 reg6c4_b3)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 i, match_cnt = 0;
	u8 toggle_para[6] = {0};

	toggle_para[0] = 0x7; /* op_code, 0x7= wlan toggle slot*/

	toggle_para[1] = interval;
	toggle_para[2] = reg6c4_b0;
	toggle_para[3] = reg6c4_b1;
	toggle_para[4] = reg6c4_b2;
	toggle_para[5] = reg6c4_b3;

	if (ARRAY_SIZE(toggle_para) !=
		ARRAY_SIZE(coex_dm->cur_toggle_para))
		return;

	if (!force_exec) {
		for (i = 1; i <= 5; i++) {
			if (toggle_para[i] != coex_dm->cur_toggle_para[i])
				break;

			match_cnt++;
		}

		if (match_cnt == 5)
			return;
	}

	for (i = 1; i <= 5; i++)
		coex_dm->cur_toggle_para[i] = toggle_para[i];

	btc->btc_fill_h2c(btc, 0x69, 6, toggle_para);
}

static void
rtw_btc_set_table(struct btc_coexist *btc, boolean force_exec, u32 val0x6c0,
		  u32 val0x6c4, u32 val0x6c8, u8 val0x6cc)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;

	if (!force_exec) {
		if (val0x6c0 == coex_dm->cur_val0x6c0 &&
		    val0x6c4 == coex_dm->cur_val0x6c4 &&
		    val0x6c8 == coex_dm->cur_val0x6c8 &&
		    val0x6cc == coex_dm->cur_val0x6cc)
			return;
	}

	btc->btc_write_4byte(btc, 0x6c0, val0x6c0);
	btc->btc_write_4byte(btc, 0x6c4, val0x6c4);
	btc->btc_write_4byte(btc, 0x6c8, val0x6c8);
	btc->btc_write_1byte(btc, 0x6cc, val0x6cc);

	coex_dm->cur_val0x6c0 = val0x6c0;
	coex_dm->cur_val0x6c4 = val0x6c4;
	coex_dm->cur_val0x6c8 = val0x6c8;
	coex_dm->cur_val0x6cc = val0x6cc;
}

static void
rtw_btc_table(struct btc_coexist *btc, boolean force_exec, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	const struct btc_chip_para *chip_para = btc->chip_para;
	u8 n;

	u32 break_table;
	u8 select_table;

	if (coex_sta->corx_en) {
		/* set WL hi-pri can break BT */
		break_table = 0xf0ffffff;
		/* set Tx response = Hi-Pri (ex: Transmitting ACK,BA,CTS) */
		select_table = 0x1b;
	} else {
		break_table = 0xffffff;
		select_table = 0x13;
	}

	coex_sta->coex_table_type = type;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], ***** Coex_Table - %d *****\n", type);
	BTC_TRACE(trace_buf);

	if (btc->board_info.btdm_ant_num == 1) {
		if (type < chip_para->table_sant_num)
			rtw_btc_set_table(btc, force_exec,
					  chip_para->table_sant[type].bt,
					  chip_para->table_sant[type].wl,
					  break_table, select_table);
	} else {
		n = type - 100;
		if (n < chip_para->table_nsant_num)
			rtw_btc_set_table(btc, force_exec,
					  chip_para->table_nsant[n].bt,
					  chip_para->table_nsant[n].wl,
					  break_table, select_table);
	}
}

static void
rtw_btc_ignore_wlan_act(struct btc_coexist *btc, boolean force_exec,
			boolean enable)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;

	u8 h2c_para[1] = {0};

	if (btc->manual_control || btc->stop_coex_dm)
		return;

	if (!force_exec && enable == coex_dm->cur_ignore_wlan_act)
		return;

	if (enable)
		h2c_para[0] |= BIT(0); /* function enable */

	btc->btc_fill_h2c(btc, 0x63, 1, h2c_para);

	coex_dm->cur_ignore_wlan_act = enable;
}

static void
rtw_btc_lps_rpwm(struct btc_coexist *btc, boolean force_exec, u8 lps_val,
		 u8 rpwm_val)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;

	if (!force_exec) {
		if (lps_val == coex_dm->cur_lps &&
		    rpwm_val == coex_dm->cur_rpwm)
			return;
	}

	btc->btc_set(btc, BTC_SET_U1_LPS_VAL, &lps_val);
	btc->btc_set(btc, BTC_SET_U1_RPWM_VAL, &rpwm_val);

	coex_dm->cur_lps = lps_val;
	coex_dm->cur_rpwm = rpwm_val;
}

static void
rtw_btc_multiport_tdma(struct btc_coexist *btc, u8 multi_port_mode)
{
#if 0
	struct struct btc_multi_port_tdma_info multiport_tdma_para;
	static u8 pre_state = BTC_MULTI_PORT_TDMA_MODE_NONE;

	if (multi_port_mode == pre_state)
		return;

	multiport_tdma_para.btc_multi_port_tdma_mode = multi_port_mode;

	switch (multi_port_mode) {
	case BTC_MULTI_PORT_TDMA_MODE_NONE:
		multiport_tdma_para.start_time_from_bcn = 0;
		multiport_tdma_para.bt_time = 0;
		break;
	case BTC_MULTI_PORT_TDMA_MODE_2G_SCC_GO:
		multiport_tdma_para.start_time_from_bcn = 65;
		multiport_tdma_para.bt_time = 35;
		break;
	case BTC_MULTI_PORT_TDMA_MODE_2G_P2P_GO:
		multiport_tdma_para.start_time_from_bcn = 55;
		multiport_tdma_para.bt_time = 45;
		break;
	}

	btc->btc_set(btc, BTC_SET_WIFI_BT_COEX_MODE, &multiport_tdma_para);

	pre_state = multi_port_mode;
#endif
}

static void
rtw_btc_tdma_check(struct btc_coexist *btc, boolean new_ps_state)
{
	u8 lps_mode = 0x0;
	u8 h2c_para[5] = {0x8, 0, 0, 0, 0};

	btc->btc_get(btc, BTC_GET_U1_LPS_MODE, &lps_mode);

	if (lps_mode) { /* already under LPS state */
		if (new_ps_state) {
			/* keep state under LPS, do nothing. */
		} else {
			/* will leave LPS state, turn off psTdma first */
			btc->btc_fill_h2c(btc, 0x60, 5, h2c_para);
		}
	} else { /* NO PS state */
		if (new_ps_state) {
			/* will enter LPS state, turn off psTdma first */
			btc->btc_fill_h2c(btc, 0x60, 5, h2c_para);
		} else {
			/* keep state under NO PS state, do nothing. */
		}
	}
}

static boolean
rtw_btc_power_save_state(struct btc_coexist *btc, u8 ps_type, u8 lps_val,
			 u8 rpwm_val)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	boolean low_pwr_dis = FALSE, result = TRUE;

	switch (ps_type) {
	case BTC_PS_WIFI_NATIVE:
		/* recover to original 32k low power setting */
		coex_sta->wl_force_lps_ctrl = FALSE;
		btc->btc_set(btc, BTC_SET_ACT_PRE_NORMAL_LPS, NULL);

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], %s == BTC_PS_WIFI_NATIVE\n", __func__);
		BTC_TRACE(trace_buf);
		break;
	case BTC_PS_LPS_ON:
		coex_sta->wl_force_lps_ctrl = TRUE;
		rtw_btc_tdma_check(btc, TRUE);
		rtw_btc_lps_rpwm(btc, NM_EXCU, lps_val, rpwm_val);
		/* when coex force to enter LPS, do not enter 32k low power. */
		low_pwr_dis = TRUE;
		btc->btc_set(btc, BTC_SET_ACT_DISABLE_LOW_POWER, &low_pwr_dis);
		/* power save must executed before psTdma. */
		btc->btc_set(btc, BTC_SET_ACT_ENTER_LPS, NULL);

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], %s == BTC_PS_LPS_ON\n", __func__);
		BTC_TRACE(trace_buf);
		break;
	case BTC_PS_LPS_OFF:
		coex_sta->wl_force_lps_ctrl = TRUE;
		rtw_btc_tdma_check(btc, FALSE);
		result = btc->btc_set(btc, BTC_SET_ACT_LEAVE_LPS, NULL);
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], %s == BTC_PS_LPS_OFF\n", __func__);
		BTC_TRACE(trace_buf);
		break;
	default:
		break;
	}

	return result;
}

static void
rtw_btc_set_tdma(struct btc_coexist *btc, u8 byte1, u8 byte2, u8 byte3,
		 u8 byte4, u8 byte5)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	u8 h2c_para[5] = {0}, ps_type = BTC_PS_WIFI_NATIVE;
	u8 real_byte1 = byte1, real_byte5 = byte5;
	boolean ap_enable = FALSE, result = FALSE;

	if (byte5 & BIT(2))
		coex_sta->tdma_bt_autoslot = TRUE;
	else
		coex_sta->tdma_bt_autoslot = FALSE;

	/* release bt-auto slot for auto-slot hang is detected!! */
	if (coex_sta->tdma_bt_autoslot)
		if (coex_sta->tdma_bt_autoslot_hang ||
		    bt_link_info->slave_role)
			byte5 = byte5 & 0xfb;
#if 1
	btc->btc_get(btc, BTC_GET_BL_WIFI_AP_MODE_ENABLE, &ap_enable);
#else
	if (btc->wifi_link_info.link_mode == BTC_LINK_ONLY_GO &&
	    btc->wifi_link_info.bhotspot &&
	    btc->wifi_link_info.bany_client_join_go)
		ap_enable = TRUE;
#endif

	if (ap_enable && (byte1 & BIT(4) && !(byte1 & BIT(5)))) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], %s == FW for 1Ant AP mode\n", __func__);
		BTC_TRACE(trace_buf);

		real_byte1 &= ~BIT(4);
		real_byte1 |= BIT(5);

		real_byte5 |= BIT(5);
		real_byte5 &= ~BIT(6);

		ps_type = BTC_PS_WIFI_NATIVE;
		rtw_btc_power_save_state(btc, ps_type, 0x0, 0x0);

	} else if (byte1 & BIT(4) && !(byte1 & BIT(5))) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], %s == Force LPS (byte1 = 0x%x)\n",
			    __func__, byte1);
		BTC_TRACE(trace_buf);

		ps_type = BTC_PS_LPS_OFF;
		if (!rtw_btc_power_save_state(btc, ps_type, 0x50, 0x4))
			result = TRUE;
	} else {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], %s == native power save (byte1 = 0x%x)\n",
			    __func__, byte1);
		BTC_TRACE(trace_buf);

		ps_type = BTC_PS_WIFI_NATIVE;
		rtw_btc_power_save_state(btc, ps_type, 0x0, 0x0);
	}

	coex_sta->wl_ps_state_fail = result;

	if (!coex_sta->wl_ps_state_fail) {
		h2c_para[0] = real_byte1;
		h2c_para[1] = byte2;
		h2c_para[2] = byte3;
		h2c_para[3] = byte4;
		h2c_para[4] = real_byte5;

		coex_dm->ps_tdma_para[0] = real_byte1;
		coex_dm->ps_tdma_para[1] = byte2;
		coex_dm->ps_tdma_para[2] = byte3;
		coex_dm->ps_tdma_para[3] = byte4;
		coex_dm->ps_tdma_para[4] = real_byte5;

		btc->btc_fill_h2c(btc, 0x60, 5, h2c_para);

	} else {
		coex_sta->cnt_wl[BTC_CNT_WL_PSFAIL]++;
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], %s == Force Leave LPS Fail (cnt = %d)\n",
			    __func__, coex_sta->cnt_wl[BTC_CNT_WL_PSFAIL]);
		BTC_TRACE(trace_buf);
	}

	if (ps_type == BTC_PS_WIFI_NATIVE)
		btc->btc_set(btc, BTC_SET_ACT_POST_NORMAL_LPS, NULL);
}

static
void rtw_btc_tdma(struct btc_coexist *btc, boolean force_exec, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	const struct btc_chip_para *chip_para = btc->chip_para;
	u8 tdma_byte4_modify, multiport_tdma = BTC_MULTI_PORT_TDMA_MODE_NONE, n;
	boolean turn_on;

	btc->btc_set_atomic(btc, &coex_dm->setting_tdma, TRUE);

	/* 0x778 = 0x1 at wifi slot (no blocking BT Low-Pri pkts) */
	tdma_byte4_modify = (bt_link_info->slave_role) ? 0x1 : 0x0;

	if (coex_sta->tdma_byte4_modify_pre != tdma_byte4_modify) {
		force_exec = TRUE;
		coex_sta->tdma_byte4_modify_pre = tdma_byte4_modify;
	}

	turn_on = (type == 0 || type == 100) ? FALSE : TRUE;

	if (!force_exec) {
		if (turn_on == coex_dm->cur_ps_tdma_on &&
		    type == coex_dm->cur_ps_tdma) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], Skip TDMA because no change TDMA(%s, %d)\n",
				    (coex_dm->cur_ps_tdma_on ? "on" : "off"),
				    coex_dm->cur_ps_tdma);
			BTC_TRACE(trace_buf);

			btc->btc_set_atomic(btc, &coex_dm->setting_tdma, FALSE);
			return;
		}
	}

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], ***** TDMA - %d *****\n", type);
	BTC_TRACE(trace_buf);

	if (turn_on) { /* enable TBTT nterrupt */
		btc->btc_write_1byte_bitmask(btc, 0x550, 0x8, 0x1);
		rtw_btc_write_scbd(btc, BTC_SCBD_TDMA, TRUE);
	} else {
		rtw_btc_write_scbd(btc, BTC_SCBD_TDMA, FALSE);
	}

	if (btc->board_info.btdm_ant_num == 1) {
		if (type < chip_para->tdma_sant_num)
			rtw_btc_set_tdma(btc,
					 chip_para->tdma_sant[type].para[0],
					 chip_para->tdma_sant[type].para[1],
					 chip_para->tdma_sant[type].para[2],
					 chip_para->tdma_sant[type].para[3],
					 (chip_para->tdma_sant[type].para[4] |
					 tdma_byte4_modify));
	} else {
		n = type - 100;
		if (n < chip_para->tdma_nsant_num)
			rtw_btc_set_tdma(btc,
					 chip_para->tdma_nsant[n].para[0],
					 chip_para->tdma_nsant[n].para[1],
					 chip_para->tdma_nsant[n].para[2],
					 chip_para->tdma_nsant[n].para[3],
					 (chip_para->tdma_nsant[n].para[4] |
					 tdma_byte4_modify));
	}

	rtw_btc_multiport_tdma(btc, multiport_tdma);

	if (!coex_sta->wl_ps_state_fail) {
		/* update pre state */
		coex_dm->cur_ps_tdma_on = turn_on;
		coex_dm->cur_ps_tdma = type;
	}

	btc->btc_set_atomic(btc, &coex_dm->setting_tdma, FALSE);
}

static void rtw_btc_set_rfe_type(struct btc_coexist *btc)
{
	struct btc_rfe_type *rfe_type = &btc->rfe_type;
	struct btc_board_info *board_info = &btc->board_info;

	switch (btc->chip_type) {
	default:
	case BTC_CHIP_RTL8822C:
		rfe_type->rfe_module_type = board_info->rfe_type;
		rfe_type->ant_switch_polarity = 0;
		rfe_type->ant_switch_exist = FALSE;
		rfe_type->ant_switch_with_bt = FALSE;
		rfe_type->ant_switch_type = BTC_SWITCH_NONE;
		rfe_type->ant_switch_diversity = FALSE;

		rfe_type->band_switch_exist = FALSE;
		rfe_type->band_switch_type = 0;
		rfe_type->band_switch_polarity = 0;

		if (btc->board_info.btdm_ant_num == 1)
			rfe_type->wlg_at_btg = TRUE;
		else
			rfe_type->wlg_at_btg = FALSE;
		break;
	case BTC_CHIP_RTL8822B:
		rfe_type->rfe_module_type = board_info->rfe_type;
		rfe_type->ant_switch_polarity = 0;
		rfe_type->ant_switch_type = BTC_SWITCH_SPDT;
		rfe_type->ant_switch_diversity = FALSE;

		if (rfe_type->rfe_module_type == 0x12 ||
		    rfe_type->rfe_module_type == 0x15 ||
		    rfe_type->rfe_module_type == 0x16)
			rfe_type->ant_switch_exist = FALSE;
		else
			rfe_type->ant_switch_exist = TRUE;

		rfe_type->band_switch_exist = FALSE;
		rfe_type->band_switch_type = 0;
		rfe_type->band_switch_polarity = 0;
		rfe_type->wlg_at_btg = FALSE;

		if (btc->board_info.btdm_ant_num == 1)
			rfe_type->ant_switch_with_bt = TRUE;
		else
			rfe_type->ant_switch_with_bt = FALSE;

		/* Ext switch buffer mux */
		btc->btc_write_1byte(btc, 0x974, 0xff);
		btc->btc_write_1byte_bitmask(btc, 0x1991, 0x3, 0x0);
		btc->btc_write_1byte_bitmask(btc, 0xcbe, 0x8, 0x0);

		break;
	}
}

static
void rtw_btc_set_ant_switch(struct btc_coexist *btc, boolean force_exec,
			    u8 ctrl_type, u8 pos_type)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	struct btc_rfe_type *rfe_type = &btc->rfe_type;
	boolean polarity_inverse;
	u8 regval = 0, u8tmp1 = 0, u8tmp2 = 0;
	u16 u16tmp1 = 0;

	if (!rfe_type->ant_switch_exist || !rfe_type->ant_switch_with_bt)
		return;

	if (!force_exec) {
		if (((ctrl_type << 8) + pos_type) == coex_dm->cur_switch_status)
			return;
	}

	if (btc->dbg_mode) {
		u8tmp1 = btc->btc_read_1byte(btc, 0xcb4);
		u8tmp2 = btc->btc_read_1byte(btc, 0xcbd);
		u16tmp1 = (btc->btc_read_2byte(btc, 0x4e) & 0x18) >> 3;
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex],(Before Set Ant Switch) 0x4c[24:23] = 0x%x, 0xcb4= 0x%x, 0xcbd= 0x%x\n",
			    u16tmp1, u8tmp1, u8tmp2);
		BTC_TRACE(trace_buf);
	}

	if (rfe_type->ant_switch_diversity)
		ctrl_type = BTC_SWITCH_CTRL_BY_ANTDIV;

	coex_dm->cur_switch_status = (ctrl_type << 8) + pos_type;
	polarity_inverse = (rfe_type->ant_switch_polarity == 1);

	switch (ctrl_type) {
	default:
	case BTC_SWITCH_CTRL_BY_BBSW:
		/*  0x4c[23] = 0 */
		btc->btc_write_1byte_bitmask(btc, 0x4e, 0x80, 0x0);
		/* 0x4c[24] = 1 */
		btc->btc_write_1byte_bitmask(btc, 0x4f, 0x01, 0x1);
		/* BB SW, DPDT use RFE_ctrl8 and RFE_ctrl9 as ctrl pin*/
		btc->btc_write_1byte_bitmask(btc, 0xcb4, 0xff, 0x77);

		if (btc->chip_type == BTC_CHIP_RTL8822B) {
			if (pos_type == BTC_SWITCH_TO_WLG_BT)
				regval = 0x3;
			else if (pos_type == BTC_SWITCH_TO_WLG)
				regval = (!polarity_inverse ? 0x2 : 0x1);
			else
				regval = (!polarity_inverse ? 0x1 : 0x2);

			btc->btc_write_1byte_bitmask(btc, 0xcbd, 0x3, regval);
		}
		break;
	case BTC_SWITCH_CTRL_BY_PTA:
		/* 0x4c[23] = 0 */
		btc->btc_write_1byte_bitmask(btc, 0x4e, 0x80, 0x0);
		/* 0x4c[24] = 1 */
		btc->btc_write_1byte_bitmask(btc, 0x4f, 0x01, 0x1);
		/* PTA,  DPDT use RFE_ctrl8 and RFE_ctrl9 as ctrl pin */
		btc->btc_write_1byte_bitmask(btc, 0xcb4, 0xff, 0x66);

		if (btc->chip_type == BTC_CHIP_RTL8822B) {
			regval = (!polarity_inverse ? 0x2 : 0x1);
			btc->btc_write_1byte_bitmask(btc, 0xcbd, 0x3, regval);
		}
		break;
	case BTC_SWITCH_CTRL_BY_ANTDIV:
		/* 0x4c[23] = 0 */
		btc->btc_write_1byte_bitmask(btc, 0x4e, 0x80, 0x0);
		/* 0x4c[24] = 1 */
		btc->btc_write_1byte_bitmask(btc, 0x4f, 0x01, 0x1);
		btc->btc_write_1byte_bitmask(btc, 0xcb4, 0xff, 0x88);
		break;
	case BTC_SWITCH_CTRL_BY_MAC:
		/*  0x4c[23] = 1 */
		btc->btc_write_1byte_bitmask(btc, 0x4e, 0x80, 0x1);

		regval = (!polarity_inverse ? 0x0 : 0x1);
		btc->btc_write_1byte_bitmask(btc, 0x64, 0x1, regval);
		break;
	case BTC_SWITCH_CTRL_BY_FW:
		/* 0x4c[23] = 0 */
		btc->btc_write_1byte_bitmask(btc, 0x4e, 0x80, 0x0);
		/* 0x4c[24] = 1 */
		btc->btc_write_1byte_bitmask(btc, 0x4f, 0x01, 0x1);
		break;
	case BTC_SWITCH_CTRL_BY_BT:
		/* 0x4c[23] = 0 */
		btc->btc_write_1byte_bitmask(btc, 0x4e, 0x80, 0x0);
		/* 0x4c[24] = 0 */
		btc->btc_write_1byte_bitmask(btc, 0x4f, 0x01, 0x0);
		break;
	}

	if (btc->dbg_mode) {
		u8tmp1 = btc->btc_read_1byte(btc, 0xcb4);
		u8tmp2 = btc->btc_read_1byte(btc, 0xcbd);
		u16tmp1 = (btc->btc_read_2byte(btc, 0x4e) & 0x18) >> 3;
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex],(After Set Ant Switch) 0x4c[24:23] = 0x%x, 0xcb4= 0x%x, 0xcbd= 0x%x\n",
			    u16tmp1, u8tmp1, u8tmp2);
		BTC_TRACE(trace_buf);
	}
}

static
void rtw_btc_set_ant_path(struct btc_coexist *btc, boolean force_exec,
			  u8 phase)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	struct btc_rfe_type *rfe_type = &btc->rfe_type;
	u8 u8tmp = 0, ctrl_type = BTC_SWITCH_CTRL_MAX,
	   pos_type = BTC_SWITCH_TO_MAX, cnt = 0;
	u32 u32tmp1 = 0;
	u16 u16tmp;

	if (!force_exec && coex_dm->cur_ant_pos_type == phase)
		return;

	coex_dm->cur_ant_pos_type = phase;

	if (btc->dbg_mode) {
		u8tmp = btc->btc_read_1byte(btc, 0x73);

		if (phase != BTC_SET_ANT_POWERON) {
			u32tmp1 = rtw_btc_read_indirect_reg(btc, 0x38);
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], (Before Ant Setup) 0x38 = 0x%x, 0x73 = 0x%x\n",
				    u32tmp1, u8tmp);
		} else {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], (Before Ant Setup) 0x73 = 0x%x\n",
				    u8tmp);
		}

		BTC_TRACE(trace_buf);
	}

	rtw_btc_read_scbd(btc, &u16tmp);
	if ((u16tmp & BTC_SCBD_BT_ONOFF) == 0)
		coex_sta->bt_disabled = TRUE;
	else
		coex_sta->bt_disabled = FALSE;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], (Before Ant Setup) BT_Disable = %d\n",
		    coex_sta->bt_disabled);
	BTC_TRACE(trace_buf);

	/* To avoid switch coex_ctrl_owner during BT IQK */
	if (rfe_type->wlg_at_btg && coex_sta->bt_iqk_state == 1) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], (Before Ant Setup) Delay by BT IQK\n");
		BTC_TRACE(trace_buf);
		while (1) {
			delay_ms(10);
			if (++cnt >= 50 || coex_sta->bt_iqk_state != 1)
				break;
		}
	}

	switch (phase) {
	case BTC_SET_ANT_POWERON:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_COEX_POWERON\n");
		BTC_TRACE(trace_buf);

		/* set Path control owner to BT at power-on step */
		if (coex_sta->bt_disabled)
			rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);
		else
			rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_BTSIDE);

		/*Caution: Don't indirect access while power on phase   */
		coex_sta->coex_running = FALSE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BBSW;
		pos_type = BTC_SWITCH_TO_BT;
		break;
	case BTC_SET_ANT_INIT:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_COEX_INIT\n");
		BTC_TRACE(trace_buf);

		rtw_btc_ltecoex_enable(btc, 0x0);

		rtw_btc_ltecoex_table(btc, BTC_CTT_WL_VS_LTE, 0xffff);

		rtw_btc_ltecoex_table(btc, BTC_CTT_BT_VS_LTE, 0xffff);

		if (coex_sta->bt_disabled) {
			/* set GNT_BT to SW low */
			rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
					   BTC_GNT_CTRL_BY_SW,
					   BTC_GNT_SET_TO_LOW);

			/* set GNT_WL to SW high */
			rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
					   BTC_GNT_CTRL_BY_SW,
					   BTC_GNT_SET_TO_HIGH);
		} else {
			/* set GNT_BT to SW high */
			rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
					   BTC_GNT_CTRL_BY_SW,
					   BTC_GNT_SET_TO_HIGH);

			/* set GNT_WL to SW low */
			rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
					   BTC_GNT_CTRL_BY_SW,
					   BTC_GNT_SET_TO_LOW);
		}

		/* set Path control owner to WL at initial step */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = FALSE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BBSW;
		pos_type = BTC_SWITCH_TO_BT;
		break;
	case BTC_SET_ANT_WONLY:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_WLANONLY_INIT\n");
		BTC_TRACE(trace_buf);

		rtw_btc_ltecoex_enable(btc, 0x0);

		rtw_btc_ltecoex_table(btc, BTC_CTT_WL_VS_LTE, 0xffff);

		rtw_btc_ltecoex_table(btc, BTC_CTT_BT_VS_LTE, 0xffff);

		/* set GNT_BT to SW Low */
		rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_SW,
				   BTC_GNT_SET_TO_LOW);

		/* Set GNT_WL to SW high */
		rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_SW,
				   BTC_GNT_SET_TO_HIGH);

		/* set Path control owner to WL at initial step */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = FALSE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BBSW;
		pos_type = BTC_SWITCH_TO_WLG;
		break;
	case BTC_SET_ANT_WOFF:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_WLAN_OFF\n");
		BTC_TRACE(trace_buf);

		/* Disable LTE Coex Function in WiFi side */
		rtw_btc_ltecoex_enable(btc, 0x0);

		/* set Path control owner to BT */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_BTSIDE);

		coex_sta->coex_running = FALSE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BT;
		pos_type = BTC_SWITCH_TO_NOCARE;
		break;
	case BTC_SET_ANT_2G:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_2G_RUNTIME\n");
		BTC_TRACE(trace_buf);

		/* set GNT_BT to PTA */
		rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_PTA,
				   BTC_GNT_SET_BY_HW);

		/* Set GNT_WL to PTA */
		rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_PTA,
				   BTC_GNT_SET_BY_HW);

		/* set Path control owner to WL at runtime step */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = TRUE;

		ctrl_type = BTC_SWITCH_CTRL_BY_PTA;
		pos_type = BTC_SWITCH_TO_NOCARE;
		break;
	case BTC_SET_ANT_5G:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_5G_RUNTIME\n");
		BTC_TRACE(trace_buf);

		/* set GNT_BT to PTA */
		rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_PTA,
				   BTC_GNT_SET_BY_HW);

		/* Set GNT_WL to SW Hi */
		rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_SW,
				   BTC_GNT_SET_TO_HIGH);

		/* set Path control owner to WL at runtime step */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = TRUE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BBSW;
		pos_type = BTC_SWITCH_TO_WLA;
		break;
	case BTC_SET_ANT_2G_FREERUN:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - 2G_FREERUN\n");
		BTC_TRACE(trace_buf);

		/* set GNT_BT to SW Hi */
		rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_SW,
				   BTC_GNT_SET_TO_HIGH);

		/* Set GNT_WL to SW Hi */
		rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_SW,
				   BTC_GNT_SET_TO_HIGH);

		/* set Path control owner to WL at runtime step */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = TRUE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BBSW;
		pos_type = BTC_SWITCH_TO_WLG;
		break;
	case BTC_SET_ANT_2G_WLBT:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - 2G_WLBT\n");
		BTC_TRACE(trace_buf);

		/* set GNT_BT to SW Hi */
		rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_SW,
				   BTC_GNT_SET_TO_HIGH);

		/* Set GNT_WL to SW Hi */
		rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_SW,
				   BTC_GNT_SET_TO_HIGH);

		/* set Path control owner to WL at runtime step */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = TRUE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BBSW;
		pos_type = BTC_SWITCH_TO_WLG_BT;
		break;
	case BTC_SET_ANT_2G_WL:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_2G_WL\n");
		BTC_TRACE(trace_buf);

		/* set GNT_BT to PTA */
		rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_PTA,
				   BTC_GNT_SET_BY_HW);

		/* Set GNT_WL to PTA */
		rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_PTA,
				   BTC_GNT_SET_BY_HW);

		/* set Path control owner to WL at runtime step */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = TRUE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BBSW;
		pos_type = BTC_SWITCH_TO_WLG;
		break;
	case BTC_SET_ANT_2G_BT:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_2G_WL\n");
		BTC_TRACE(trace_buf);

		/* set GNT_BT to PTA */
		rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_PTA,
				   BTC_GNT_SET_BY_HW);

		/* Set GNT_WL to PTA */
		rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_PTA,
				   BTC_GNT_SET_BY_HW);

		/* set Path control owner to WL at runtime step */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = TRUE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BBSW;
		pos_type = BTC_SWITCH_TO_BT;
		break;
	case BTC_SET_ANT_BTMP:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_BTMPMODE\n");
		BTC_TRACE(trace_buf);

		/* Disable LTE Coex Function in WiFi side */
		rtw_btc_ltecoex_enable(btc, 0x0);

		/* set GNT_BT to SW Hi */
		rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_SW,
				   BTC_GNT_SET_TO_HIGH);

		/* Set GNT_WL to SW Lo */
		rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_SW,
				   BTC_GNT_SET_TO_LOW);

		/* set Path control owner to WL */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = FALSE;

		ctrl_type = BTC_SWITCH_CTRL_BY_BBSW;
		pos_type = BTC_SWITCH_TO_BT;
		break;
	case BTC_SET_ANT_MCC:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ***** set_ant_path - PHASE_MCC\n");
		BTC_TRACE(trace_buf);

		/* set GNT_BT to PTA */
		rtw_btc_set_gnt_bt(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_PTA,
				   BTC_GNT_SET_BY_HW);

		/* Set GNT_WL to PTA */
		rtw_btc_set_gnt_wl(btc, BTC_GNT_BLOCK_RFC_BB,
				   BTC_GNT_CTRL_BY_PTA,
				   BTC_GNT_SET_BY_HW);

		/* set Path control owner to WL at runtime step */
		rtw_btc_coex_ctrl_owner(btc, BTC_OWNER_WLSIDE);

		coex_sta->coex_running = TRUE;

		ctrl_type = BTC_SWITCH_CTRL_BY_FW;
		pos_type = BTC_SWITCH_TO_NOCARE;
		break;
	}

	if (ctrl_type < BTC_SWITCH_CTRL_MAX && pos_type < BTC_SWITCH_TO_MAX)
		rtw_btc_set_ant_switch(btc, force_exec, ctrl_type, pos_type);

	if (btc->dbg_mode) {
		u8tmp = btc->btc_read_1byte(btc, 0x73);

		if (phase != BTC_SET_ANT_POWERON) {
			u32tmp1 = rtw_btc_read_indirect_reg(btc, 0x38);
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], (After Ant Setup) 0x38 = 0x%x, 0x73 = 0x%x\n",
				    u32tmp1, u8tmp);
		} else {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], (After Ant Setup) 0x73 = 0x%x\n",
				    u8tmp);
		}

		BTC_TRACE(trace_buf);
	}
}

static u8 rtw_btc_algorithm(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	u8 algorithm = BTC_COEX_NOPROFILE;
	u8 profile_map = 0;

	if (bt_link_info->sco_exist)
		profile_map = profile_map | BIT(0);

	if (bt_link_info->hid_exist)
		profile_map = profile_map | BIT(1);

	if (bt_link_info->a2dp_exist)
		profile_map = profile_map | BIT(2);

	if (bt_link_info->pan_exist)
		profile_map = profile_map | BIT(3);

	switch (profile_map) {
	default:
	case 0:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], No BT link exists!!!\n");
		algorithm = BTC_COEX_NOPROFILE;
		break;
	case 1:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = HFP only\n");
		algorithm = BTC_COEX_HFP;
		break;
	case 2:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = HID only\n");
		algorithm = BTC_COEX_HID;
		break;
	case 3:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = SCO + HID ==> HID\n");
		algorithm = BTC_COEX_HID;
		break;
	case 4:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = A2DP only\n");

		/* OPP may disappear during CPT_for_WiFi test */
		if (coex_sta->bt_multi_link)
			algorithm = BTC_COEX_A2DP_PAN;
		else
			algorithm = BTC_COEX_A2DP;
		break;
	case 5:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = SCO + A2DP ==> HID + A2DP\n");
		algorithm = BTC_COEX_A2DP_HID;
		break;
	case 6:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = HID + A2DP\n");
		algorithm = BTC_COEX_A2DP_HID;
		break;
	case 7:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = SCO + HID + A2DP ==> HID + A2DP\n");
		algorithm = BTC_COEX_A2DP_HID;
		break;
	case 8:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = PAN(EDR) only\n");
		algorithm = BTC_COEX_PAN;
		break;
	case 9:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = SCO + PAN(EDR) ==> HID + PAN(EDR)\n");
		algorithm = BTC_COEX_PAN_HID;
		break;
	case 10:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = HID + PAN(EDR)\n");
		algorithm = BTC_COEX_PAN_HID;
		break;
	case 11:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = SCO + HID + PAN(EDR) ==> HID + PAN(EDR)\n");
		algorithm = BTC_COEX_PAN_HID;
		break;
	case 12:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = A2DP + PAN(EDR)\n");
		algorithm = BTC_COEX_A2DP_PAN;
		break;
	case 13:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = SCO + A2DP + PAN(EDR) ==> A2DP + PAN(EDR)\n");
		algorithm = BTC_COEX_A2DP_PAN_HID;
		break;
	case 14:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = HID + A2DP + PAN(EDR) ==> A2DP + PAN(EDR)\n");
		algorithm = BTC_COEX_A2DP_PAN_HID;
		break;
	case 15:
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT Profile = SCO + HID + A2DP + PAN(EDR) ==> A2DP + PAN(EDR)\n");
		algorithm = BTC_COEX_A2DP_PAN_HID;
		break;
	}

	BTC_TRACE(trace_buf);
	return algorithm;
}

static void rtw_btc_action_coex_all_off(struct btc_coexist *btc)
{
	u8 table_case, tdma_case;

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	/* To avoid  rtw_btc_set_ant_path here */
	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		table_case = 2;
		tdma_case = 0;
	} else { /* Non-Shared-Ant */
		table_case = 100;
		tdma_case = 100;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_freerun(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 lna_lvl = 1;
	u32 traffic_direct;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE, "[BTCoex], ***** freerun\n");
	BTC_TRACE(trace_buf);

	coex_sta->coex_freerun = TRUE;
	
	btc->btc_get(btc, BTC_GET_U4_WIFI_TRAFFIC_DIRECTION, &traffic_direct);

	rtw_btc_table(btc, NM_EXCU, 100);
	rtw_btc_tdma(btc, NM_EXCU, 100);

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G_FREERUN);

	/*btc->btc_set(btc, BTC_SET_BL_BT_LNA_CONSTRAIN_LEVEL, &lna_lvl);*/

	/*rtw_btc_update_wl_ch_info(btc, BTC_MEDIA_CONNECT);*/

	rtw_btc_write_scbd(btc, BTC_SCBD_FIX2M, FALSE);

	if (coex_sta->wl_gl_busy) {

		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, TRUE);

		if (traffic_direct == BTC_WIFI_TRAFFIC_TX) {

		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[0])) {
			rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 4);
			rtw_btc_set_wl_tx_power(btc, NM_EXCU, 9);
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 6);
		} else if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[1])) {
			rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 4);
			rtw_btc_set_wl_tx_power(btc, NM_EXCU, 7);
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 8);
		} else if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[2])) {
			rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 4);
			rtw_btc_set_wl_tx_power(btc, NM_EXCU, 5);
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 10);
		} else {
			rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 4);
			rtw_btc_set_wl_tx_power(btc, NM_EXCU, 3);
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 12);
		}
	}

	if (traffic_direct == BTC_WIFI_TRAFFIC_RX ){
		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[0])) {
			rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 5);
			rtw_btc_set_wl_tx_power(btc, NM_EXCU, 7);
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 6);
		} else if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[1])) {
			rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 5);
			rtw_btc_set_wl_tx_power(btc, NM_EXCU, 5);
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 8);
		} else if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[2])) {
			rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 5);
			rtw_btc_set_wl_tx_power(btc, NM_EXCU, 3);
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 10);
		} else {
			rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 5);
			rtw_btc_set_wl_tx_power(btc, NM_EXCU, 1);
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 12);
		}
	}

	} else {
		rtw_btc_set_bt_rx_gain(btc, FC_EXCU, 7);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, TRUE);
		rtw_btc_set_bt_tx_power(btc, FC_EXCU, 0x0);
		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0x0);
	}
}

static void rtw_btc_action_rf4ce(struct btc_coexist *btc)
{
	u8 table_case, tdma_case;

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		table_case = 9;
		tdma_case = 16;
	} else { /* Non-Shared-Ant */
		table_case = 100;
		tdma_case = 100;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}


static void rtw_btc_action_bt_whql_test(struct btc_coexist *btc)
{
	u8 table_case, tdma_case;

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		table_case = 2;
		tdma_case = 0;
	} else { /* Non-Shared-Ant */
		table_case = 100;
		tdma_case = 100;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_relink(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	u8 table_case, tdma_case;

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		table_case = 1;
		tdma_case = 0;
	} else { /* Non-Shared-Ant */
		table_case = 100;
		tdma_case = 100;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_idle(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	struct btc_wifi_link_info *link_info = &btc->wifi_link_info;
	u8 table_case, tdma_case;

	if (btc->chip_type == BTC_CHIP_RTL8822B) {
		if (coex_dm->bt_status == BTC_BTSTATUS_NCON_IDLE &&
		    BTC_RSSI_HIGH(coex_dm->wl_rssi_state[1]))
			rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G_WLBT);
		else
			rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);
	} else {
		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);
	}

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		if (!coex_sta->wl_gl_busy) {
			table_case = 10;
			tdma_case = 3;
		} else if (coex_dm->bt_status == BTC_BTSTATUS_NCON_IDLE &&
			   coex_sta->wl_noisy_level == 0) {
			table_case = 15;
			tdma_case = 7;
		} else {
			table_case = 10;
			tdma_case = 7;
		}
	} else { /* Non-Shared-Ant */
		if (!coex_sta->wl_gl_busy) {
			table_case = 112;
			tdma_case = 104;
		} else if ((coex_sta->bt_ble_scan_type & 0x2) &&
			    coex_dm->bt_status == BTC_BTSTATUS_NCON_IDLE) {
			table_case = 114;
			tdma_case = 103;
		} else {
			table_case = 112;
			tdma_case = 103;
		}
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_inquiry(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct	btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	boolean wl_connected = FALSE, wl_hi_pri = FALSE;
	u8 table_case, tdma_case;

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	btc->btc_get(btc, BTC_GET_BL_WIFI_CONNECTED, &wl_connected);

	if (coex_sta->wl_linkscan_proc || coex_sta->wl_hi_pri_task1 ||
	    coex_sta->wl_hi_pri_task2)
		wl_hi_pri = TRUE;

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		if (wl_hi_pri) {
			if (coex_sta->bt_page) {
				BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
					    "[BTCoex], bt page +  wifi hi-pri task\n");

				table_case = 10;

				if (bt_link_info->a2dp_exist &&
				    !bt_link_info->pan_exist)
					tdma_case = 11;
				else if (coex_sta->wl_hi_pri_task1)
					tdma_case = 6;
				else
					tdma_case = 7;
			} else {
				BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
					    "[BTCoex], bt inquiry +  wifi hi-pri task\n");

				table_case = 10;
				tdma_case = 8;
			}
		} else if (coex_sta->wl_gl_busy) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], bt inq/page +  wifi busy\n");

			table_case = 10;
			tdma_case = 10;
		} else if (wl_connected) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], bt inq/page +  wifi connected\n");

			table_case = 10;
			tdma_case = 10;
		} else {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], bt inq/page +  wifi not-connected\n");

			table_case = 2;
			tdma_case = 0;
		}
	} else { /* Non_Shared-Ant */
		if (wl_hi_pri) {
			if (coex_sta->bt_page) {
				BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
					    "[BTCoex], bt page +  wifi hi-pri task\n");

				table_case = 113;

				if (bt_link_info->a2dp_exist &&
				    !bt_link_info->pan_exist)
					tdma_case = 111;
				else if (coex_sta->wl_hi_pri_task1)
					tdma_case = 106;
				else
					tdma_case = 108;
			} else {
				BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
					    "[BTCoex], bt inquiry +  wifi hi-pri task\n");

				table_case = 113;
				tdma_case = 108;
			}
		} else if (coex_sta->wl_gl_busy) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], bt inq/page +  wifi busy\n");

			table_case = 113;
			tdma_case = 110;
		} else if (wl_connected) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], bt inq/page +  wifi connected\n");

			table_case = 113;
			tdma_case = 110;
		} else {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], bt inq/page +  wifi not-connected\n");

			table_case = 100;
			tdma_case = 100;
		}
	}

	BTC_TRACE(trace_buf);

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_mr(struct btc_coexist *btc)
{
	struct btc_wifi_link_info_ext *link_info_ext = &btc->wifi_link_info_ext;
	u8 table_case, tdma_case;

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		if (!link_info_ext->is_all_under_5g) {
			if (btc->chip_type == BTC_CHIP_RTL8822B)
				rtw_btc_set_ant_path(btc, NM_EXCU,
						     BTC_SET_ANT_2G_WLBT);
			else
				rtw_btc_set_ant_path(btc, NM_EXCU,
						     BTC_SET_ANT_2G);

			table_case = 0;
			tdma_case = 0;

			/* Enter MIMO Power Save, 0:enable */
			rtw_btc_mimo_ps(btc, NM_EXCU, 0);
		} else {
			rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_5G);

			table_case = 2;
			tdma_case = 0;

			/* No MIMO Power Save, 3:disable */
			rtw_btc_mimo_ps(btc, NM_EXCU, 3);
		}
	} else { /* Non-Shared-Ant */
		if (!link_info_ext->is_all_under_5g) {
			rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

			table_case = 100;
			tdma_case = 100;
		} else {
			rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_5G);

			table_case = 100;
			tdma_case = 100;
		}
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_hfp(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 table_case, tdma_case;

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		if (coex_sta->bt_multi_link) {
			table_case = 9;
			tdma_case = 17;
		} else {
			table_case = 7;
			tdma_case = 5;
		}
	} else { /* Non-Shared-Ant */
		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[3]) &&
		    BTC_RSSI_HIGH(coex_dm->bt_rssi_state[0]) &&
		    coex_sta->wl_gl_busy) {
			rtw_btc_action_freerun(btc);
			return;
		}

		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		if (coex_sta->bt_multi_link) {
			table_case = 115;
			tdma_case = 117;
		} else {
			if (coex_sta->bt_esco_mode)
				table_case = 106;
			else
				table_case = 105;

			tdma_case = 100;
		}
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_hid(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 table_case, tdma_case;
	boolean tx_overhead = FALSE;
	u32 wl_bw = 1;

	btc->btc_get(btc, BTC_GET_U4_WIFI_BW, &wl_bw);

	tx_overhead = coex_sta->bt_hid_lo_pri_tx_overhead;

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		if (coex_sta->bt_ble_exist) { /* RCU */
			if (!coex_sta->wl_gl_busy)
				table_case = 14;
			else if (coex_sta->bt_slave_latency)
				table_case = 9;
			else
				table_case = 15;

			if (coex_sta->wl_gl_busy)
				tdma_case = 8;
			else
				tdma_case = 4;
		} else { /* Legacy HID  */
			if (tx_overhead) {
				table_case = 9;
				tdma_case = 18;
			} else if (wl_bw == 0) { /* if 11bg mode */
				table_case = 8;
				tdma_case = 4;
			} else {
				table_case = 9;
				tdma_case = 4;
			}
		}
	} else { /* Non-Shared-Ant */
		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[3]) &&
		    BTC_RSSI_HIGH(coex_dm->bt_rssi_state[0]) &&
		    coex_sta->bt_ble_exist && coex_sta->wl_gl_busy) {
			rtw_btc_action_freerun(btc);
			return;
		}

		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		if (tx_overhead) {
			table_case = 113;
			tdma_case = 118;
		} else if (coex_sta->bt_ble_exist) { /* BLE */
			table_case = 113;

			if (coex_sta->wl_gl_busy)
				tdma_case = 106;
			else
				tdma_case = 104;
		} else {
			table_case = 113;
			tdma_case = 104;
		}
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_a2dp(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 table_case, tdma_case;
	boolean ap_enable = FALSE;

	btc->btc_get(btc, BTC_GET_BL_WIFI_AP_MODE_ENABLE, &ap_enable);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		if (coex_sta->bt_a2dp_sink) { /* A2DP Sink */
			if (ap_enable) {
				table_case = 2;
				tdma_case = 0;
			} else {
				table_case = 9;
				tdma_case = 18;
			}
		} else { /* A2DP */
			if (coex_sta->wl_gl_busy && coex_sta->bt_init_scan) {
				if (coex_sta->wl_noisy_level == 0)
					table_case = 15;
				else
					table_case = 9;
			} else if (coex_sta->wl_gl_busy &&
				   !coex_sta->bt_init_scan) {
				if (coex_sta->wl_noisy_level == 0)
					table_case = 14;
				else
					table_case = 9;
			} else { /* wifi idle  */
				table_case = 14;
			}

			if (coex_sta->cnt_wl[BTC_CNT_WL_CONNPKT] > 0 ||
			    !coex_sta->wl_gl_busy)
				tdma_case = 14;
			else
				tdma_case = 13;
		}
	} else { /* Non-Shared-Ant */
		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[3]) &&
		    BTC_RSSI_HIGH(coex_dm->bt_rssi_state[0]) &&
		    coex_sta->wl_gl_busy) {
			rtw_btc_action_freerun(btc);
			return;
		}

		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		table_case = 112;

		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[1]))
			tdma_case = 112;
		else
			tdma_case = 113;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_pan(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 table_case, tdma_case;

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		if (coex_sta->wl_noisy_level == 0)
			table_case = 13;
		else
			table_case = 9;

		if (!coex_sta->wl_gl_busy)
			tdma_case = 19;
		else
			tdma_case = 18;
	} else { /* Non-Shared-Ant */
		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[3]) &&
		    BTC_RSSI_HIGH(coex_dm->bt_rssi_state[0]) &&
		    coex_sta->wl_gl_busy) {
			rtw_btc_action_freerun(btc);
			return;
		}

		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		table_case = 115;

		if (coex_sta->wl_gl_busy)
			tdma_case = 117;
		else
			tdma_case = 119;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_a2dp_hid(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 table_case, tdma_case;

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		table_case = 9;

		if (coex_sta->cnt_wl[BTC_CNT_WL_CONNPKT] > 0 ||
		    !coex_sta->wl_gl_busy)
			tdma_case = 14;
		else
			tdma_case = 13;
	} else { /* Non-Shared-Ant */
		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[3]) &&
		    BTC_RSSI_HIGH(coex_dm->bt_rssi_state[0]) &&
		    coex_sta->wl_gl_busy) {
			rtw_btc_action_freerun(btc);
			return;
		}

		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		table_case = 113;

		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[1]))
			tdma_case = 112;
		else
			tdma_case = 113;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_a2dp_pan(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 table_case, tdma_case;
	boolean wl_cpt_test = FALSE, bt_cpt_test = FALSE;

	if (btc->board_info.customer_id == RT_CID_LENOVO_CHINA &&
	    coex_sta->cnt_wl[BTC_CNT_WL_SCANAP] <= 10 &&
	    coex_sta->wl_iot_peer == BTC_IOT_PEER_ATHEROS) {
		if (BTC_RSSI_LOW(coex_dm->wl_rssi_state[2]))
			wl_cpt_test = TRUE;
		else
			bt_cpt_test = TRUE;
	}

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		if (wl_cpt_test) {
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 20);

			if (coex_sta->wl_gl_busy) {
				table_case = 20;
				tdma_case = 17;
			} else {
				table_case = 10;
				tdma_case = 15;
			}
		} else if (bt_cpt_test) {
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);

			table_case = 11;
			tdma_case = 15;
		} else {
			rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);

			if (coex_sta->wl_noisy_level == 0)
				table_case = 13;
			else
				table_case = 9;

			if (coex_sta->wl_gl_busy)
				tdma_case = 15;
			else
				tdma_case = 20;
		}
	} else { /* Non-Shared-Ant */
		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[3]) &&
		    BTC_RSSI_HIGH(coex_dm->bt_rssi_state[0]) &&
		    coex_sta->wl_gl_busy) {
			rtw_btc_action_freerun(btc);
			return;
		}

		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		table_case = 112;

		if (coex_sta->wl_gl_busy)
			tdma_case = 115;
		else
			tdma_case = 120;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_bt_pan_hid(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 table_case, tdma_case;

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		table_case = 9;

		if (!coex_sta->wl_gl_busy)
			tdma_case = 19;
		else
			tdma_case = 18;
	} else { /* Non-Shared-Ant */
		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[3]) &&
		    BTC_RSSI_HIGH(coex_dm->bt_rssi_state[0]) &&
		    coex_sta->wl_gl_busy) {
			rtw_btc_action_freerun(btc);
			return;
		}

		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		table_case = 113;

		if (coex_sta->wl_gl_busy)
			tdma_case = 117;
		else
			tdma_case = 119;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}


static void rtw_btc_action_bt_a2dp_pan_hid(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 table_case, tdma_case;

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		table_case = 9;

		if (coex_sta->wl_gl_busy)
			tdma_case = 15;
		else
			tdma_case = 20;
	} else { /* Non-Shared-Ant */
		if (BTC_RSSI_HIGH(coex_dm->wl_rssi_state[3]) &&
		    BTC_RSSI_HIGH(coex_dm->bt_rssi_state[0]) &&
		    coex_sta->wl_gl_busy) {
			rtw_btc_action_freerun(btc);
			return;
		}

		rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

		rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
		rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
		rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

		table_case = 113;

		if (coex_sta->wl_gl_busy)
			tdma_case = 115;
		else
			tdma_case = 120;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_wl_under5g(struct btc_coexist *btc)
{
	u8 table_case, tdma_case;

	rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_5G);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	rtw_btc_write_scbd(btc, BTC_SCBD_FIX2M, FALSE);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		table_case = 0;
		tdma_case = 0;
	} else { /* Non-Shared-Ant */
		table_case = 100;
		tdma_case = 100;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_wl_only(struct btc_coexist *btc)
{
	u8 table_case, tdma_case;

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], ***** wlan only -- under 2g\n");
	BTC_TRACE(trace_buf);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		table_case = 2;
		tdma_case = 0;
	} else { /* Non-Shared-Ant */
		table_case = 100;
		tdma_case = 100;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_wl_native_lps(struct btc_coexist *btc)
{
	struct btc_wifi_link_info_ext *link_info_ext = &btc->wifi_link_info_ext;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	u8 table_case, tdma_case;

	if (link_info_ext->is_all_under_5g)
		return;

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		if (bt_link_info->pan_exist)
			table_case = 2;
		else
			table_case = 7;
		tdma_case = 0;
	} else { /* Non-Shared-Ant */
		if (bt_link_info->pan_exist)
			table_case = 104;
		else
			table_case = 101;
		tdma_case = 100;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_wl_linkscan(struct btc_coexist *btc)
{
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	u8 table_case, tdma_case;

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		if (bt_link_info->pan_exist) {
			table_case = 9;
			tdma_case = 8;
		} else if (bt_link_info->a2dp_exist) {
			table_case = 9;
			tdma_case = 11;
		} else {
			table_case = 9;
			tdma_case = 8;
		}
	} else { /* Non-Shared-Ant */
		if (bt_link_info->pan_exist) {
			table_case = 112;
			tdma_case = 108;
		} else if (bt_link_info->a2dp_exist) {
			table_case = 112;
			tdma_case = 111;
		} else {
			table_case = 112;
			tdma_case = 108;
		}
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_wl_not_connected(struct btc_coexist *btc)
{
	u8 table_case, tdma_case;

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		table_case = 2;
		tdma_case = 0;
	} else { /* Non-Shared-Ant */
		table_case = 100;
		tdma_case = 100;
	}

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_wl_connected(struct btc_coexist *btc)
{
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 algorithm;

	algorithm = rtw_btc_algorithm(btc);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], coex algorithm = %s\n",
		    coex_algo_string[algorithm]);
	BTC_TRACE(trace_buf);

	switch (algorithm) {
	case BTC_COEX_HFP:
		rtw_btc_action_bt_hfp(btc);
		break;
	case BTC_COEX_HID:
		rtw_btc_action_bt_hid(btc);
		break;
	case BTC_COEX_A2DP:
		rtw_btc_action_bt_a2dp(btc);
		break;
	case BTC_COEX_PAN:
		rtw_btc_action_bt_pan(btc);
		break;
	case BTC_COEX_A2DP_HID:
		rtw_btc_action_bt_a2dp_hid(btc);
		break;
	case BTC_COEX_A2DP_PAN:
		rtw_btc_action_bt_a2dp_pan(btc);
		break;
	case BTC_COEX_PAN_HID:
		rtw_btc_action_bt_pan_hid(btc);
		break;
	case BTC_COEX_A2DP_PAN_HID:
		rtw_btc_action_bt_a2dp_pan_hid(btc);
		break;
	default:
	case BTC_COEX_NOPROFILE:
		rtw_btc_action_bt_idle(btc);
		break;
	}

	coex_dm->cur_algorithm = algorithm;
}

static void rtw_btc_action_wl_multiport25g(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	u8 table_case, tdma_case;

	rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_MCC);

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	rtw_btc_write_scbd(btc, BTC_SCBD_FIX2M, FALSE);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		if (coex_sta->bt_setup_link ||
		    coex_sta->cnt_bt[BTC_CNT_BT_RELINK] != 0) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport25g(), BT Relink!!\n");

			table_case = 24;
			tdma_case = 0;
		} else if (coex_sta->bt_inq_page) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport25g(), BT Inq-Page!!\n");

			table_case = 22;
			tdma_case = 0;
		} else {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport25g(), BT idle or busy!!\n");

			table_case = 22;
			tdma_case = 0;
		}
	} else { /* Non-Shared-Ant */
		if (coex_sta->bt_setup_link ||
		    coex_sta->cnt_bt[BTC_CNT_BT_RELINK] != 0) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport25g(), BT Relink!!\n");

			table_case = 100;
			tdma_case = 100;
		} else if (coex_sta->bt_inq_page) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport25g(), BT Inq-Page!!\n");

			table_case = 118;
			tdma_case = 100;
		} else {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport25g(), BT idle or busy!!\n");

			table_case = 118;
			tdma_case = 100;
		}
	}

	BTC_TRACE(trace_buf);

	rtw_btc_table(btc, NM_EXCU, table_case);
	rtw_btc_tdma(btc, NM_EXCU, tdma_case);
}

static void rtw_btc_action_wl_multiport2g(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	struct btc_wifi_link_info *link_info = &btc->wifi_link_info;
	u8 table_case = 0xff, tdma_case = 0xff;

	rtw_btc_set_wl_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_bt_tx_power(btc, NM_EXCU, 0);
	rtw_btc_set_wl_rx_gain(btc, NM_EXCU, FALSE);
	rtw_btc_set_bt_rx_gain(btc, NM_EXCU, 7);

	rtw_btc_write_scbd(btc, BTC_SCBD_FIX2M, FALSE);

	if (btc->board_info.btdm_ant_num == 1) { /* Shared-Ant */
		if (coex_sta->bt_setup_link ||
		    coex_sta->cnt_bt[BTC_CNT_BT_RELINK] != 0) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport2g, BT Relink!!\n");

			rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

			table_case = 0;
			tdma_case = 0;
		} else if (coex_sta->bt_inq_page) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport2g, BT Inq-Page!!\n");

			rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

			table_case = 0;
			tdma_case = 0;
		} else if (coex_sta->bt_profile_num == 0) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport2g, BT idle!!\n");

			rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

			if (link_info->link_mode == BTC_LINK_ONLY_GO &&
			    coex_sta->wl_traffic_dir == BTC_WIFI_TRAFFIC_RX) {
				table_case = 15;
				tdma_case = 7;
			} else {
				table_case = 2;
				tdma_case = 0;
			}
		} else if (coex_sta->wl_linkscan_proc) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], wifi_multiport2g, WL scan!!\n");

			rtw_btc_action_wl_linkscan(btc);
		} else {
			rtw_btc_set_ant_path(btc, NM_EXCU, BTC_SET_ANT_2G);

			if (!coex_sta->bt_multi_link &&
			    (bt_link_info->sco_exist ||
			     bt_link_info->hid_exist ||
			     coex_sta->bt_ble_exist)) {
				BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
					    "[BTCoex], wifi_multiport2g, 2G multi-port + BT HID/HFP/RCU!!\n");

				table_case = 0;
				tdma_case = 0;
			} else {
				switch (link_info->link_mode) {
#if 0
				case BTC_LINK_2G_SCC_GO_STA:
					BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
						    "[BTCoex], wifi_multiport2g, 2G_SCC_GO_STA + BT busy!!\n");

					table_case = 9;
					tdma_case = 17;
					break;
				case BTC_LINK_ONLY_GO:
					BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
						    "[BTCoex], wifi_singleport2g, Only_P2PGO with client-join + BT busy!!\n");

					table_case = 9;
					tdma_case = 18;
					break;
#endif
				default:
					BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
						    "[BTCoex], wifi_multiport2g, Other multi-port + BT busy!!\n");

					if (!bt_link_info->pan_exist)
						table_case = 0;
					else
						table_case = 7;

					tdma_case = 0;
					break;
				}
			}
		}
	} else {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], wifi_multiport2g, Non_Shared_Ant!!\n");
		BTC_TRACE(trace_buf);

		rtw_btc_action_freerun(btc);
		return;
	}

	BTC_TRACE(trace_buf);

	if (table_case != 0xff && tdma_case != 0xff) {
		rtw_btc_table(btc, NM_EXCU, table_case);
		rtw_btc_tdma(btc, NM_EXCU, tdma_case);
	}
}

static void rtw_btc_run_coex(struct btc_coexist *btc, u8 reason)
{
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_wifi_link_info_ext *link_info_ext = &btc->wifi_link_info_ext;
	struct btc_wifi_link_info *link_info = &btc->wifi_link_info;
	boolean wl_connected = FALSE, wl_32k = false, rf4ce_en = FALSE,
		wl_busy = FALSE;
	boolean scan = FALSE, link = FALSE, roam = FALSE, under_4way = FALSE;

	btc->btc_get(btc, BTC_GET_BL_WIFI_SCAN, &scan);
	btc->btc_get(btc, BTC_GET_BL_WIFI_LINK, &link);
	btc->btc_get(btc, BTC_GET_BL_WIFI_ROAM, &roam);
	btc->btc_get(btc, BTC_GET_BL_WIFI_4_WAY_PROGRESS, &under_4way);
	btc->btc_get(btc, BTC_GET_BL_WIFI_CONNECTED, &wl_connected);
	btc->btc_get(btc, BTC_GET_BL_WIFI_LW_PWR_STATE, &wl_32k);
	btc->btc_get(btc, BTC_GET_BL_RF4CE_CONNECTED, &rf4ce_en);
	btc->btc_get(btc, BTC_GET_BL_WIFI_BUSY, &wl_busy);
	btc->btc_get(btc, BTC_GET_U4_WIFI_TRAFFIC_DIRECTION,
		     &coex_sta->wl_traffic_dir);

	/* update wl busy-idle state  */
	if (wl_busy && !coex_sta->wl_gl_busy) {
		coex_sta->wl_gl_busy = TRUE;
		coex_sta->cnt_wl[BTC_CNT_WL_STAYBUSY] = 6;
	}

	if (scan || link || roam || under_4way ||
	    reason == BTC_RSN_2GSCANSTART ||
	    reason == BTC_RSN_2GSWITCHBAND ||
	    reason == BTC_RSN_2GCONSTART ||
	    reason == BTC_RSN_2GSPECIALPKT) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], scan = %d, link = %d, roam = %d 4way = %d!!!\n",
			    scan, link, roam, under_4way);
		BTC_TRACE(trace_buf);
		coex_sta->wl_linkscan_proc = TRUE;
	} else {
		coex_sta->wl_linkscan_proc = FALSE;
	}

	/* update wifi_link_info_ext variable */
	rtw_btc_update_wl_link_info(btc, reason);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], RunCoexistMechanism()=> reason = %d\n", reason);
	BTC_TRACE(trace_buf);

	coex_sta->coex_run_reason = reason;

	if (btc->manual_control) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RunCoexistMechanism(), return for Manual CTRL!!\n");
		BTC_TRACE(trace_buf);
		return;
	}

	if (btc->stop_coex_dm) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RunCoexistMechanism(), return for Stop Coex DM!!\n");
		BTC_TRACE(trace_buf);
		return;
	}

	if (coex_sta->wl_under_ips) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RunCoexistMechanism(), return for wifi is under IPS!!\n");
		BTC_TRACE(trace_buf);
		return;
	}

	if (coex_sta->wl_under_lps && wl_32k) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RunCoexistMechanism(), return for wifi is under LPS-32K!!\n");
		BTC_TRACE(trace_buf);
		return;
	}

	if (!coex_sta->coex_running) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RunCoexistMechanism(), return for coex_running = FALSE!!\n");
		BTC_TRACE(trace_buf);
		return;
	}

	if (coex_sta->coex_freeze && !coex_sta->bt_setup_link) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RunCoexistMechanism(), return for coex_freeze!!\n");
		BTC_TRACE(trace_buf);
		return;
	}

	coex_sta->cnt_wl[BTC_CNT_WL_COEXRUN]++;
	coex_sta->coex_freerun = FALSE;

#if 0
	/* Just for 8822c 3-Ant freerun test */
	if (btc->board_info.btdm_ant_num == 2) {
		rtw_btc_action_freerun(btc);
		goto exit;
	}
#endif

	if (coex_sta->bt_msft_mr_exist && wl_connected) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RunCoexistMechanism(), microsoft MR!!\n");
		BTC_TRACE(trace_buf);

		coex_sta->wl_coex_mode = BTC_WLINK_BTMR;
		rtw_btc_action_bt_mr(btc);
		goto exit;
	}

	/* No MIMO Power Save, 3:disable */
	rtw_btc_mimo_ps(btc, NM_EXCU, 3);

	/* Pure-5G Coex Process */
	if (link_info_ext->is_all_under_5g) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], WiFi is under 5G!!\n");
		BTC_TRACE(trace_buf);

		coex_sta->wl_coex_mode = BTC_WLINK_5G;
		rtw_btc_action_wl_under5g(btc);
		goto exit;
	}

	if (link_info_ext->is_mcc_25g) {
		/* 0x1860 should be implmented by WLFW for mcc_25g */
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], WiFi is under mcc dual-band!!\n");
		BTC_TRACE(trace_buf);

		coex_sta->wl_coex_mode = BTC_WLINK_25GMPORT;
		rtw_btc_action_wl_multiport25g(btc);
		goto exit;
	}

	/* if multi-port or P2PGO+Client_Join  */
	if (link_info_ext->num_of_active_port > 1 ||
	    (link_info->link_mode == BTC_LINK_ONLY_GO &&
	     !link_info->bhotspot && link_info->bany_client_join_go)) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], WiFi is under scc-2g/mcc-2g/p2pGO-only!!\n");
		BTC_TRACE(trace_buf);

		if (link_info->link_mode == BTC_LINK_ONLY_GO)
			coex_sta->wl_coex_mode = BTC_WLINK_2GGO;
		else
			coex_sta->wl_coex_mode = BTC_WLINK_2GMPORT;
		rtw_btc_action_wl_multiport2g(btc);
		goto exit;
	}

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], WiFi is single-port 2G!!\n");
	BTC_TRACE(trace_buf);

	if (link_info->link_mode == BTC_LINK_ONLY_GC)
		coex_sta->wl_coex_mode = BTC_WLINK_2GGC;
	else
		coex_sta->wl_coex_mode = BTC_WLINK_2G1PORT;

	rtw_btc_write_scbd(btc, BTC_SCBD_FIX2M, FALSE);

	if (coex_sta->bt_disabled) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT is disabled!!\n");
		BTC_TRACE(trace_buf);

		if (rf4ce_en) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], ***** rf4ce enable\n");
			BTC_TRACE(trace_buf);

			if (wl_connected)
				rtw_btc_action_rf4ce(btc);
			else
				rtw_btc_action_wl_not_connected(btc);
		} else {
			rtw_btc_action_wl_only(btc);
		}
		goto exit;
	}

	if (coex_sta->wl_under_lps && !coex_sta->wl_force_lps_ctrl) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RunCoexistMechanism(), wifi is under LPS!!\n");
		BTC_TRACE(trace_buf);
		rtw_btc_action_wl_native_lps(btc);
		goto exit;
	}

	if (coex_sta->bt_whck_test) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT is under WHCK TEST!!\n");
		BTC_TRACE(trace_buf);
		rtw_btc_action_bt_whql_test(btc);
		goto exit;
	}

	if (coex_sta->bt_setup_link ||
	    coex_sta->cnt_bt[BTC_CNT_BT_RELINK] != 0) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT is re-link!!\n");
		BTC_TRACE(trace_buf);
		rtw_btc_action_bt_relink(btc);
		goto exit;
	}

	if (coex_sta->bt_inq_page) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT is under inquiry/page!!\n");
		BTC_TRACE(trace_buf);
		rtw_btc_action_bt_inquiry(btc);
		goto exit;
	}

	if (coex_dm->bt_status == BTC_BTSTATUS_NCON_IDLE ||
	    coex_dm->bt_status == BTC_BTSTATUS_CON_IDLE) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex],  BT Is idle!!\n");
		BTC_TRACE(trace_buf);
		rtw_btc_action_bt_idle(btc);
		goto exit;
	}

	if (coex_sta->wl_linkscan_proc) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], wifi is under linkscan process!!\n");
		BTC_TRACE(trace_buf);
		rtw_btc_action_wl_linkscan(btc);
		goto exit;
	}

	if (wl_connected) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], wifi is under connected!!\n");
		BTC_TRACE(trace_buf);
		rtw_btc_action_wl_connected(btc);
	} else {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], wifi is under not-connected!!\n");
		BTC_TRACE(trace_buf);
		rtw_btc_action_wl_not_connected(btc);
	}

exit:
	rtw_btc_gnt_workaround(btc, NM_EXCU, coex_sta->wl_coex_mode);
	rtw_btc_limited_wl(btc);
}

static void rtw_btc_init_coex_dm(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	u8 i;
	/* force to reset coex mechanism */

	btc->stop_coex_dm = FALSE;
	btc->auto_report = TRUE;
	btc->dbg_mode = FALSE;

	for (i = 0; i < BTC_CNT_WL_MAX; i++)
		coex_sta->cnt_wl[i] = 0;

	for (i = 0; i < BTC_CNT_BT_MAX; i++)
		coex_sta->cnt_bt[i] = 0;

	for (i = 0; i < ARRAY_SIZE(coex_dm->bt_rssi_state); i++)
		coex_dm->bt_rssi_state[i] = BTC_RSSI_STATE_LOW;

	for (i = 0; i < ARRAY_SIZE(coex_dm->wl_rssi_state); i++)
		coex_dm->wl_rssi_state[i] = BTC_RSSI_STATE_LOW;

	coex_dm->setting_tdma = FALSE;

	rtw_btc_query_bt_info(btc);
}

static void
rtw_btc_init_hw_config(struct btc_coexist *btc, boolean back_up,
		       boolean wifi_only)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	struct btc_rfe_type *rfe_type = &btc->rfe_type;
	const struct btc_chip_para *chip_para = btc->chip_para;
	u8 u8tmp = 0, i = 0;
	u32 u32tmp1 = 0, u32tmp2 = 0, u32tmp3 = 0;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], 1Ant Init HW Config!!\n");
	BTC_TRACE(trace_buf);

	u32tmp1 = rtw_btc_read_indirect_reg(btc, 0x38);
	u32tmp2 = rtw_btc_read_indirect_reg(btc, 0x54);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], (Before Init HW config) 0x38= 0x%x, 0x54= 0x%x\n",
		    u32tmp1, u32tmp2);
	BTC_TRACE(trace_buf);

	coex_sta->bt_reg_vendor_ac = 0xffff;
	coex_sta->bt_reg_vendor_ae = 0xffff;

	coex_sta->ant_isolation = chip_para->ant_isolation;
	coex_sta->wl_ps_state_fail = FALSE;

	coex_sta->score_board_WB = 0;
	coex_sta->wl_coex_mode = BTC_WLINK_MAX;
	coex_dm->cur_bt_lna_lvl = 0;

	for (i = 0; i <= 9; i++)
		coex_sta->bt_afh_map[i] = 0;

	/* Setup RF front end type */
	rtw_btc_set_rfe_type(btc);

	if (btc->chip_type == BTC_CHIP_RTL8822B) {
		if (rfe_type->rfe_module_type == 2 ||
		    rfe_type->rfe_module_type == 4)
			rtw_btc_write_scbd(btc, BTC_SCBD_EXTFEM, TRUE);
		else
			rtw_btc_write_scbd(btc, BTC_SCBD_EXTFEM, FALSE);
	}

	/* 0xf0[15:12] --> Chip kt information */
	coex_sta->kt_ver = (btc->btc_read_1byte(btc, 0xf1) & 0xf0) >> 4;

	/* enable TBTT nterrupt */
	btc->btc_write_1byte_bitmask(btc, 0x550, 0x8, 0x1);

	/* BT report packet sample rate	 */
	/* 0x790[5:0]=0x5 */
	u8tmp = btc->btc_read_1byte(btc, 0x790);
	u8tmp &= 0xc0;
	u8tmp |= 0x5;
	btc->btc_write_1byte(btc, 0x790, u8tmp);

	/* Enable BT counter statistics */
	btc->btc_write_1byte(btc, 0x778, 0x1);

	/* Enable PTA (3-wire function form BT side) */
	btc->btc_write_1byte_bitmask(btc, 0x40, 0x20, 0x1);
	btc->btc_write_1byte_bitmask(btc, 0x41, 0x02, 0x1);

	/* Enable PTA (tx/rx signal form WiFi side) */
	btc->btc_write_1byte_bitmask(btc, 0x4c6, 0x10, 0x1);
	/*GNT_BT=1 while select both */
	btc->btc_write_1byte_bitmask(btc, 0x763, 0x10, 0x1);

	/* To avoid RF parameter error */
	btc->btc_set_rf_reg(btc, BTC_RF_B, 0x1, 0xfffff, 0x40000);

	/* PTA parameter */
	rtw_btc_table(btc, FC_EXCU, 0);
	rtw_btc_tdma(btc, FC_EXCU, 0);

	/* Antenna config */
	if (coex_sta->wl_rf_state_off) {
		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_WOFF);
		btc->stop_coex_dm = TRUE;

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], *****  %s (RF Off)\n", __func__);
		BTC_TRACE(trace_buf);
	} else if (wifi_only) {
		coex_sta->corx_en = FALSE;
		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_WONLY);
		btc->stop_coex_dm = TRUE;
	} else {
		coex_sta->corx_en = TRUE;
		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_INIT);
		btc->stop_coex_dm = FALSE;
	}

	u32tmp1 = rtw_btc_read_indirect_reg(btc, 0x38);
	u32tmp2 = rtw_btc_read_indirect_reg(btc, 0x54);

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], (After Init HW config) 0x38= 0x%x, 0x54= 0x%x\n",
		    u32tmp1, u32tmp2);
	BTC_TRACE(trace_buf);
}


void rtw_btc_ex_power_on_setting(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_board_info *board_info = &btc->board_info;
	u8 u8tmp = 0x0;
	u16 u16tmp = 0x0;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE, "[BTCoex], %s !!\n", __func__);
	BTC_TRACE(trace_buf);

	btc->stop_coex_dm = TRUE;
	coex_sta->wl_rf_state_off = FALSE;

	switch (btc->chip_type) {
	default:
	case BTC_CHIP_RTL8822C:
		btc->chip_para = &btc_chip_para_8822c;
		break;
	}

	/* enable BB, REG_SYS_FUNC_EN such that we can write 0x948 correctly. */
	u16tmp = btc->btc_read_2byte(btc, 0x2);
	btc->btc_write_2byte(btc, 0x2, u16tmp | BIT(0) | BIT(1));

	/* Setup RF front end type */
	rtw_btc_set_rfe_type(btc);

	/* Set Antenna Path to BT side */
	rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_POWERON);

	/* SD1 Chunchu red x issue */
	btc->btc_write_1byte(btc, 0xff1a, 0x0);

	rtw_btc_gnt_debug(btc, TRUE);

	board_info->btdm_ant_pos = BTC_ANTENNA_AT_MAIN_PORT;
}

void rtw_btc_ex_pre_load_firmware(struct btc_coexist *btc) {}

void rtw_btc_ex_init_hw_config(struct btc_coexist *btc, boolean wifi_only)
{
	rtw_btc_init_hw_config(btc, TRUE, wifi_only);
}

void rtw_btc_ex_init_coex_dm(struct btc_coexist *btc)
{
	rtw_btc_init_coex_dm(btc);
}

void rtw_btc_ex_display_simple_coex_info(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	const struct btc_chip_para *chip_para = btc->chip_para;
	struct btc_rfe_type *rfe_type = &btc->rfe_type;
	struct btc_board_info *board_info = &btc->board_info;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;

	u8 *cli_buf = btc->cli_buf;
	u32 bt_patch_ver = 0, bt_coex_ver = 0, val = 0;
	u8 * const p = &coex_sta->bt_afh_map[0];

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n _____[BT Coexist info]____");
	CL_PRINTF(cli_buf);

	if (btc->manual_control) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n __[Under Manual Control]_");
		CL_PRINTF(cli_buf);
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n _________________________");
		CL_PRINTF(cli_buf);
	}

	if (btc->stop_coex_dm) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n ____[Coex is STOPPED]____");
		CL_PRINTF(cli_buf);
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n _________________________");
		CL_PRINTF(cli_buf);
	}

	if (!coex_sta->bt_disabled &&
	    (coex_sta->bt_supported_version == 0 ||
	     coex_sta->bt_supported_version == 0xffff) &&
	     coex_sta->cnt_wl[BTC_CNT_WL_COEXINFO2] % 3 == 0) {
		btc->btc_get(btc, BTC_GET_U4_SUPPORTED_FEATURE,
			     &coex_sta->bt_supported_feature);

		btc->btc_get(btc, BTC_GET_U4_SUPPORTED_VERSION,
			     &coex_sta->bt_supported_version);

		val = btc->btc_get_bt_reg(btc, 3, 0xac);

		coex_sta->bt_reg_vendor_ac = (u16)(val & 0xffff);

		val = btc->btc_get_bt_reg(btc, 3, 0xae);

		coex_sta->bt_reg_vendor_ae = (u16)(val & 0xffff);

		btc->btc_get(btc, BTC_GET_U4_BT_PATCH_VER, &bt_patch_ver);
		btc->bt_info.bt_get_fw_ver = bt_patch_ver;

		if (coex_sta->bt_profile_num > 0)
			btc->btc_get_bt_afh_map_from_bt(btc, 0, p);
	}

	/* BT coex. info. */
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = %d/ %d/ %s / %d",
		   "Ant PG Num/ Mech/ Pos/ RFE", board_info->pg_ant_num,
		   board_info->btdm_ant_num,
		   (board_info->btdm_ant_pos ==
		    BTC_ANTENNA_AT_MAIN_PORT ? "Main" : "Aux"),
		   rfe_type->rfe_module_type);
	CL_PRINTF(cli_buf);

	bt_coex_ver = ((coex_sta->bt_supported_version & 0xff00) >> 8);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = %d_%02x/ %d_%02x/ 0x%02x/ 0x%02x (%s)",
		   "Ver Coex/ Para/ BT_Dez/ BT_Rpt",
		   coex_ver_date, coex_ver, chip_para->para_ver_date,
		   chip_para->para_ver, bt_desired_ver, bt_coex_ver,
		   (bt_coex_ver == 0xff ? "Unknown" :
		   (coex_sta->bt_disabled ? "BT-disable" :
		   (bt_coex_ver >= bt_desired_ver ?
		    "Match" : "Mis-Match"))));
	CL_PRINTF(cli_buf);

	/* BT Status */
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %s", "BT status",
		   ((coex_sta->bt_disabled) ? ("disabled") :
		   ((coex_sta->bt_inq_page) ? ("inquiry/page") :
		   ((coex_dm->bt_status == BTC_BTSTATUS_NCON_IDLE) ?
		    "non-connected idle" :
		    ((coex_dm->bt_status == BTC_BTSTATUS_CON_IDLE) ?
		    "connected-idle" : "busy")))));
	CL_PRINTF(cli_buf);

	/* HW Settings */
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d",
		   "0x770(Hi-pri rx/tx)", coex_sta->hi_pri_rx,
		   coex_sta->hi_pri_tx);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d %s",
		   "0x774(Lo-pri rx/tx)", coex_sta->lo_pri_rx,
		   coex_sta->lo_pri_tx, (bt_link_info->slave_role ?
		   "(Slave!!)" : (coex_sta->tdma_bt_autoslot_hang ?
		   "(auto-slot hang!!)" : "")));
	CL_PRINTF(cli_buf);
}

void rtw_btc_ex_display_coex_info(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	const struct btc_chip_para *chip_para = btc->chip_para;
	struct btc_rfe_type *rfe_type = &btc->rfe_type;
	struct btc_board_info *board_info = &btc->board_info;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;

	u8 *cli_buf = btc->cli_buf;
	u8 u8tmp[4], i, ps_tdma_case = 0;
	u16 u16tmp[4];
	u32 u32tmp[4], phyver = 0;
	u32 fa_ofdm, fa_cck, cca_ofdm, cca_cck;
	u32 fw_ver = 0, bt_patch_ver = 0, bt_coex_ver = 0, val = 0;
	boolean lte_coex_on = FALSE, is_bt_reply = FALSE;
	u8 * const p = &coex_sta->bt_afh_map[0];

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n ============[BT Coexist info %s]============",
		   chip_para->chip_name);
	CL_PRINTF(cli_buf);

	if (btc->manual_control) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n ============[Under Manual Control]============");
		CL_PRINTF(cli_buf);
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n ==========================================");
		CL_PRINTF(cli_buf);
	} else if (btc->stop_coex_dm) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n ============[Coex is STOPPED]============");
		CL_PRINTF(cli_buf);
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n ==========================================");
		CL_PRINTF(cli_buf);
	} else if (!coex_sta->coex_running) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n ============[Coex Running = False]============");
		CL_PRINTF(cli_buf);
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n ==========================================");
		CL_PRINTF(cli_buf);
	} else if (coex_sta->coex_freeze) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n ============[coex_freeze]============");
		CL_PRINTF(cli_buf);
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n ==========================================");
		CL_PRINTF(cli_buf);
	}

	if (!coex_sta->bt_disabled &&
	     coex_sta->cnt_wl[BTC_CNT_WL_COEXINFO1] % 3 == 0) {
		if (coex_sta->bt_supported_version == 0 ||
		    coex_sta->bt_supported_version == 0xffff) {
			btc->btc_get(btc, BTC_GET_U4_SUPPORTED_VERSION,
				     &coex_sta->bt_supported_version);

			if (coex_sta->bt_supported_version > 0 &&
			    coex_sta->bt_supported_version < 0xffff)
				is_bt_reply = TRUE;
		}

		if (coex_sta->bt_profile_num > 0) {
			btc->btc_get_bt_afh_map_from_bt(btc, 0, p);
			val = btc->btc_get_bt_reg(btc, 1, 0xa);
			coex_sta->bt_reg_modem_a = (u16)((val & 0x1c0) >> 6);
			val = btc->btc_get_bt_reg(btc, 0, 0x2);
			coex_sta->bt_reg_rf_2 = (u16)val;
		}
	}

	if (is_bt_reply) {
		btc->btc_get(btc, BTC_GET_U4_SUPPORTED_FEATURE,
			     &coex_sta->bt_supported_feature);

		coex_sta->bt_slave_latency =
			((coex_sta->bt_supported_feature & BIT(11)) == TRUE);

		val = btc->btc_get_bt_reg(btc, 3, 0xac);
		coex_sta->bt_reg_vendor_ac = (u16)(val & 0xffff);

		val = btc->btc_get_bt_reg(btc, 3, 0xae);
		coex_sta->bt_reg_vendor_ae = (u16)(val & 0xffff);

		btc->btc_get(btc, BTC_GET_U4_BT_PATCH_VER, &bt_patch_ver);
		btc->bt_info.bt_get_fw_ver = bt_patch_ver;
	}

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %s/ %s / %d",
		   "Ant PG Num/ Mech/ Pos/ RFE", board_info->pg_ant_num,
		   (board_info->btdm_ant_num == 1 ? "Shared" : "Non-Shared"),
		   (board_info->btdm_ant_pos == BTC_ANTENNA_AT_MAIN_PORT ?
		   "Main" : "Aux"), rfe_type->rfe_module_type);
	CL_PRINTF(cli_buf);

	bt_patch_ver = btc->bt_info.bt_get_fw_ver;
	btc->btc_get(btc, BTC_GET_U4_WIFI_FW_VER, &fw_ver);
	phyver = btc->btc_get_bt_phydm_version(btc);
	bt_coex_ver = ((coex_sta->bt_supported_version & 0xff00) >> 8);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = %d_%02x/ %d_%02x/ 0x%02x/ 0x%02x (%s)",
		   "Ver Coex/ Para/ BT_Dez/ BT_Rpt",
		   coex_ver_date, coex_ver, chip_para->para_ver_date,
		   chip_para->para_ver, bt_desired_ver, bt_coex_ver,
		   (bt_coex_ver == 0xff ? "Unknown" :
		   (coex_sta->bt_disabled ? "BT-disable" :
		   (bt_coex_ver >= bt_desired_ver ?
		    "Match" : "Mis-Match"))));
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = 0x%x/ 0x%x/ v%d/ %c",
		   "W_FW/ B_FW/ Phy/ Kt", fw_ver, bt_patch_ver, phyver,
		   coex_sta->kt_ver + 65);
	CL_PRINTF(cli_buf);

	/* wifi status */
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s",
		   "============[Wifi Status]============");
	CL_PRINTF(cli_buf);
	btc->btc_disp_dbg_msg(btc, BTC_DBG_DISP_WIFI_STATUS);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s",
		   "============[BT Status]============");
	CL_PRINTF(cli_buf);
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %s/ %ddBm/ %d/ %d",
		   "BT status/ rssi/ retryCnt/ popCnt",
		   ((coex_sta->bt_disabled) ? ("disabled") :
		    ((coex_sta->bt_inq_page) ? ("inquiry-page") :
		    ((coex_dm->bt_status == BTC_BTSTATUS_NCON_IDLE) ?
		    "non-connecte-idle" : ((coex_dm->bt_status ==
		    BTC_BTSTATUS_CON_IDLE) ? "connected-idle" : "busy")))),
		    coex_sta->bt_rssi - 100, coex_sta->cnt_bt[BTC_CNT_BT_RETRY],
		    coex_sta->cnt_bt[BTC_CNT_BT_POPEVENT]);
	CL_PRINTF(cli_buf);

	if (coex_sta->bt_profile_num != 0)
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n %-35s = %s%s%s%s%s%s (multilink = %d)",
			   "Profiles", ((bt_link_info->a2dp_exist) ?
			   ((coex_sta->bt_a2dp_sink) ? "A2DP sink," :
			    "A2DP,") : ""),
			   ((bt_link_info->sco_exist) ? "HFP," : ""),
			   ((bt_link_info->hid_exist) ?
			   ((coex_sta->bt_ble_exist) ? "HID(RCU)" :
			   ((coex_sta->bt_hid_slot >= 2) ? "HID(4/18)," :
			   "HID(2/18),")) : ""), ((bt_link_info->pan_exist) ?
			   ((coex_sta->bt_opp_exist) ? "OPP," : "PAN,") :
			   ""), ((coex_sta->bt_ble_voice) ? "Voice," : ""),
			   ((coex_sta->bt_msft_mr_exist) ? "MR" : ""),
			   coex_sta->bt_multi_link);
	else
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %s",
			   "Profiles",
			   (coex_sta->bt_msft_mr_exist) ? "MR" : "None");

	CL_PRINTF(cli_buf);

	if (bt_link_info->a2dp_exist) {
		if (btc->chip_type != BTC_CHIP_RTL8822C)
			CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
				   "\r\n %-35s = %s/ %d/ 0x%x/ 0x%x",
				   "CQDDR/Bitpool/V_ID/D_name",
				   ((coex_sta->bt_fix_2M) ? "On" : "Off"),
				   coex_sta->bt_a2dp_bitpool,
				   coex_sta->bt_a2dp_vendor_id,
				   coex_sta->bt_a2dp_device_name);
		else
			CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
				   "\r\n %-35s = %s/ %d/ 0x%x/ 0x%x",
				   "Fix2M/Bitpool/V_ID/D_name",
				   ((coex_sta->bt_fix_2M) ? "On" : "Off"),
				   coex_sta->bt_a2dp_bitpool,
				   coex_sta->bt_a2dp_vendor_id,
				   coex_sta->bt_a2dp_device_name);

		CL_PRINTF(cli_buf);
	}

	if (bt_link_info->hid_exist) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d",
			   "HID PairNum", coex_sta->bt_hid_pair_num);
		CL_PRINTF(cli_buf);
	}

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %s/ %d/ %s/ 0x%x",
		   "Role/RoleSwCnt/IgnWla/Feature",
		   ((bt_link_info->slave_role) ? "Slave" : "Master"),
		   coex_sta->cnt_bt[BTC_CNT_BT_ROLESWITCH],
		   ((coex_dm->cur_ignore_wlan_act) ? "Yes" : "No"),
		   coex_sta->bt_supported_feature);
	CL_PRINTF(cli_buf);

	if (coex_sta->bt_ble_scan_en) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n %-35s = 0x%x/ 0x%x/ 0x%x/ 0x%x",
			   "BLEScan Type/TV/Init/Ble",
			   coex_sta->bt_ble_scan_type,
			   (coex_sta->bt_ble_scan_type & 0x1 ?
				    coex_sta->bt_ble_scan_para[0] : 0x0),
			   (coex_sta->bt_ble_scan_type & 0x2 ?
				    coex_sta->bt_ble_scan_para[1] : 0x0),
			   (coex_sta->bt_ble_scan_type & 0x4 ?
				    coex_sta->bt_ble_scan_para[2] : 0x0));
		CL_PRINTF(cli_buf);
	}

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = %d/ %d/ %d/ %d/ %d/ %d/ %d %s",
		   "Init/ReLink/IgnWl/Pag/Inq/iqk/iqkF",
		   coex_sta->cnt_bt[BTC_CNT_BT_REINIT],
		   coex_sta->cnt_bt[BTC_CNT_BT_SETUPLINK],
		   coex_sta->cnt_bt[BTC_CNT_BT_IGNWLANACT],
		   coex_sta->cnt_bt[BTC_CNT_BT_PAGE],
		   coex_sta->cnt_bt[BTC_CNT_BT_INQ],
		   coex_sta->cnt_bt[BTC_CNT_BT_IQK],
		   coex_sta->cnt_bt[BTC_CNT_BT_IQKFAIL],
		   (coex_sta->bt_setup_link ? "(Relink!!)" : ""));
	CL_PRINTF(cli_buf);

	rtw_btc_read_scbd(btc, &u16tmp[0]);

	if (coex_sta->bt_reg_vendor_ae == 0xffff ||
	    coex_sta->bt_reg_vendor_ac == 0xffff)
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n %-35s = x/ x/ 0x%04x",
			   "0xae[4]/0xac[1:0]/ScBd(B->W)", u16tmp[0]);
	else
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n %-35s = 0x%x/ 0x%x/ 0x%x/ 0x%x/ 0x%04x/ %s",
			   "ae/ac/m_a[8:6]/rf_2/ScBd(B->W)/path",
			   coex_sta->bt_reg_vendor_ae,
			   coex_sta->bt_reg_vendor_ac,
			   coex_sta->bt_reg_modem_a,
			   coex_sta->bt_reg_rf_2, u16tmp[0],
			   ((coex_sta->bt_reg_vendor_ae & BIT(4)) ? "S1" : "S0"
			   ));
	CL_PRINTF(cli_buf);

	if (coex_sta->bt_profile_num > 0) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n %-35s = %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x",
			   "AFH MAP", coex_sta->bt_afh_map[0],
			   coex_sta->bt_afh_map[1], coex_sta->bt_afh_map[2],
			   coex_sta->bt_afh_map[3], coex_sta->bt_afh_map[4],
			   coex_sta->bt_afh_map[5], coex_sta->bt_afh_map[6],
			   coex_sta->bt_afh_map[7], coex_sta->bt_afh_map[8],
			   coex_sta->bt_afh_map[9]);
		CL_PRINTF(cli_buf);
	}

	for (i = 0; i < BTC_BTINFO_SRC_BT_IQK; i++) {
		if (coex_sta->cnt_bt_info_c2h[i]) {
			CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
				   "\r\n %-35s = %02x %02x %02x %02x %02x %02x %02x (%d)",
				   glbt_info_src[i],
				   coex_sta->bt_info_c2h[i][0],
				   coex_sta->bt_info_c2h[i][1],
				   coex_sta->bt_info_c2h[i][2],
				   coex_sta->bt_info_c2h[i][3],
				   coex_sta->bt_info_c2h[i][4],
				   coex_sta->bt_info_c2h[i][5],
				   coex_sta->bt_info_c2h[i][6],
				   coex_sta->cnt_bt_info_c2h[i]);
			CL_PRINTF(cli_buf);
		}
	}

	if (btc->manual_control)
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s",
			   "============[mechanisms] (before Manual)============");
	else
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s",
			   "============[Mechanisms]============");

	CL_PRINTF(cli_buf);

	ps_tdma_case = coex_dm->cur_ps_tdma;
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = %02x %02x %02x %02x %02x (case-%d, %s)",
		   "TDMA",
		   coex_dm->ps_tdma_para[0], coex_dm->ps_tdma_para[1],
		   coex_dm->ps_tdma_para[2], coex_dm->ps_tdma_para[3],
		   coex_dm->ps_tdma_para[4], ps_tdma_case,
		   (coex_dm->cur_ps_tdma_on ? "TDMA-On" : "TDMA-Off"));
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %s/ %s",
		   "Coex_Mode/Free_Run",
		   coex_mode_string[coex_sta->wl_coex_mode],
		   ((coex_sta->coex_freerun) ? "Yes" : "No"));

	CL_PRINTF(cli_buf);

	u32tmp[0] = btc->btc_read_4byte(btc, 0x6c0);
	u32tmp[1] = btc->btc_read_4byte(btc, 0x6c4);
	u32tmp[2] = btc->btc_read_4byte(btc, 0x6c8);
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = %d/ 0x%x/ 0x%x/ 0x%x",
		   "Table/0x6c0/0x6c4/0x6c8", coex_sta->coex_table_type,
		   u32tmp[0], u32tmp[1], u32tmp[2]);
	CL_PRINTF(cli_buf);

	u8tmp[0] = btc->btc_read_1byte(btc, 0x778);
	u32tmp[0] = btc->btc_read_4byte(btc, 0x6cc);
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = 0x%x/ 0x%x/ 0x%04x/ %d/ %s",
		   "0x778/0x6cc/ScBd(W->B)/RunCnt/Rsn", u8tmp[0], u32tmp[0],
		   coex_sta->score_board_WB,
		   coex_sta->cnt_wl[BTC_CNT_WL_COEXRUN],
		   run_reason_string[coex_sta->coex_run_reason]);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = %02x %02x %02x (RF-Ch = %d)", "AFH Map to BT",
		   coex_dm->wl_chnl_info[0], coex_dm->wl_chnl_info[1],
		   coex_dm->wl_chnl_info[2], coex_sta->wl_center_ch);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %s/ %s/ %s/ %d/ %d",
		   "AntDiv/BtCtrlLPS/LPRA/PsFail/g_busy",
		   ((board_info->ant_div_cfg) ? "On" : "Off"),
		   ((coex_sta->wl_force_lps_ctrl) ? "On" : "Off"),
		   ((coex_dm->cur_low_penalty_ra) ? "On" : "Off"),
		   coex_sta->cnt_wl[BTC_CNT_WL_PSFAIL], coex_sta->wl_gl_busy);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d/ %d/ %d/ %d",
		   "Null All/Retry/Ack/BT_Empty/BT_Late",
		   coex_sta->wl_fw_dbg_info[1], coex_sta->wl_fw_dbg_info[2],
		   coex_sta->wl_fw_dbg_info[3], coex_sta->wl_fw_dbg_info[4],
		   coex_sta->wl_fw_dbg_info[5]);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d/ %s",
		   "TDMA_Togg_cnt/WL5ms_cnt/WL5ms_off",
		   coex_sta->wl_fw_dbg_info[6], coex_sta->wl_fw_dbg_info[7],
		   ((coex_sta->is_no_wl_5ms_extend) ? "Yes" : "No"));
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d/ %s/ %s/ %d",
		   "WL_TxPw/BT_TxPw/WL_Rx/BT_Rx/BT_LNA",
		   coex_dm->cur_wl_pwr_lvl, coex_dm->cur_bt_pwr_lvl,
		   ((coex_dm->cur_wl_rx_low_gain_en) ? "On" : "Off"),
		   ((coex_dm->cur_bt_rx_low_gain_en) ? "On" : "Off"),
		   coex_dm->cur_bt_lna_lvl);
	CL_PRINTF(cli_buf);

	u32tmp[0] = rtw_btc_read_indirect_reg(btc, 0x38);
	lte_coex_on = ((u32tmp[0] & BIT(7)) >> 7) ? TRUE : FALSE;

	if (lte_coex_on) {
		u32tmp[0] = rtw_btc_read_indirect_reg(btc, 0xa0);
		u32tmp[1] = rtw_btc_read_indirect_reg(btc, 0xa4);

		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = 0x%x/ 0x%x",
			   "LTE Coex Table W_L/B_L", u32tmp[0] & 0xffff,
			   u32tmp[1] & 0xffff);
		CL_PRINTF(cli_buf);

		u32tmp[0] = rtw_btc_read_indirect_reg(btc, 0xa8);
		u32tmp[1] = rtw_btc_read_indirect_reg(btc, 0xac);
		u32tmp[2] = rtw_btc_read_indirect_reg(btc, 0xb0);
		u32tmp[3] = rtw_btc_read_indirect_reg(btc, 0xb4);

		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n %-35s = 0x%x/ 0x%x/ 0x%x/ 0x%x",
			   "LTE Break Table W_L/B_L/L_W/L_B",
			   u32tmp[0] & 0xffff, u32tmp[1] & 0xffff,
			   u32tmp[2] & 0xffff, u32tmp[3] & 0xffff);
		CL_PRINTF(cli_buf);
	}

	/* Hw setting		 */
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s",
		   "============[Hw setting]============");
	CL_PRINTF(cli_buf);

	u32tmp[0] = rtw_btc_read_indirect_reg(btc, 0x38);
	u32tmp[1] = rtw_btc_read_indirect_reg(btc, 0x54);
	u8tmp[0] = btc->btc_read_1byte(btc, 0x73);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %s/ %s",
		   "LTE Coex/Path Owner", ((lte_coex_on) ? "On" : "Off"),
		   ((u8tmp[0] & BIT(2)) ? "WL" : "BT"));
	CL_PRINTF(cli_buf);

	if (lte_coex_on) {
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n %-35s = %d/ %d/ %d/ %d",
			   "LTE 3Wire/OPMode/UART/UARTMode",
			   (int)((u32tmp[0] & BIT(6)) >> 6),
			   (int)((u32tmp[0] & (BIT(5) | BIT(4))) >> 4),
			   (int)((u32tmp[0] & BIT(3)) >> 3),
			   (int)(u32tmp[0] & (BIT(2) | BIT(1) | BIT(0))));
		CL_PRINTF(cli_buf);

		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d",
			   "LTE_Busy/UART_Busy",
			   (int)((u32tmp[1] & BIT(1)) >> 1),
			   (int)(u32tmp[1] & BIT(0)));
		CL_PRINTF(cli_buf);
	}
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = RF:%s_BB:%s/ RF:%s_BB:%s/ %s",
		   "GNT_WL_Ctrl/GNT_BT_Ctrl/Dbg",
		   ((u32tmp[0] & BIT(12)) ? "SW" : "HW"),
		   ((u32tmp[0] & BIT(8)) ? "SW" : "HW"),
		   ((u32tmp[0] & BIT(14)) ? "SW" : "HW"),
		   ((u32tmp[0] & BIT(10)) ? "SW" : "HW"),
		   ((u8tmp[0] & BIT(3)) ? "On" : "Off"));
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d",
		   "GNT_WL/GNT_BT", (int)((u32tmp[1] & BIT(2)) >> 2),
		   (int)((u32tmp[1] & BIT(3)) >> 3));
	CL_PRINTF(cli_buf);

	if (btc->chip_type != BTC_CHIP_RTL8822C) {
		u32tmp[0] = btc->btc_read_4byte(btc, 0xcb0);
		u32tmp[1] = btc->btc_read_4byte(btc, 0xcb4);
		u8tmp[0] = btc->btc_read_1byte(btc, 0xcba);
		u8tmp[1] = btc->btc_read_1byte(btc, 0xcbd);
		u8tmp[2] = btc->btc_read_1byte(btc, 0xc58);
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n %-35s = 0x%04x/ 0x%04x/ 0x%02x/ 0x%02x/ 0x%02x %s",
			   "cb0/cb4/cba/cbd/c58", u32tmp[0],
			   u32tmp[1], u8tmp[0], u8tmp[1], u8tmp[2],
			   ((u8tmp[1] & 0x1) == 0x1 ? "(BT_WL5G)" : "(WL2G)"));
		CL_PRINTF(cli_buf);
	} else {
		u32tmp[0] = btc->btc_read_4byte(btc, 0x1c38);
		u8tmp[0] = btc->btc_read_1byte(btc, 0x1860);
		u8tmp[1] = btc->btc_read_1byte(btc, 0x4160);
		u8tmp[2] = btc->btc_read_1byte(btc, 0x1c32);
		CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
			   "\r\n %-35s = %d/ %d/ %d/ %d",
			   "1860[3]/4160[3]/1c30[22]/1c38[28]",
			   (int)((u8tmp[0] & BIT(3)) >> 3),
			   (int)((u8tmp[1] & BIT(3)) >> 3),
			   (int)((u8tmp[2] & BIT(6)) >> 6),
			   (int)((u32tmp[0] & BIT(28)) >> 28));
		CL_PRINTF(cli_buf);
	}

	u32tmp[0] = btc->btc_read_4byte(btc, 0x430);
	u32tmp[1] = btc->btc_read_4byte(btc, 0x434);
	u16tmp[0] = btc->btc_read_2byte(btc, 0x42a);
	u8tmp[0] = btc->btc_read_1byte(btc, 0x426);
	u8tmp[1] = btc->btc_read_1byte(btc, 0x45e);
	u8tmp[2] = btc->btc_read_1byte(btc, 0x455);
	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = 0x%x/ 0x%x/ 0x%x/ 0x%x/ 0x%x/ 0x%x",
		   "430/434/42a/026/45e[3]/455",
		   u32tmp[0], u32tmp[1], u16tmp[0], u8tmp[0],
		   (int)((u8tmp[1] & BIT(3)) >> 3), u8tmp[2]);
	CL_PRINTF(cli_buf);

	u32tmp[0] = btc->btc_read_4byte(btc, 0x4c);
	u8tmp[2] = btc->btc_read_1byte(btc, 0x64);
	u8tmp[0] = btc->btc_read_1byte(btc, 0x4c6);
	u8tmp[1] = btc->btc_read_1byte(btc, 0x40);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = 0x%x/ 0x%x/ 0x%x/ 0x%x/ 0x%x",
		   "4c[24:23]/64[0]/4c6[4]/40[5]/RF_0x1",
		   (int)(u32tmp[0] & (BIT(24) | BIT(23))) >> 23, u8tmp[2] & 0x1,
		   (int)((u8tmp[0] & BIT(4)) >> 4),
		   (int)((u8tmp[1] & BIT(5)) >> 5),
		   (int)(btc->btc_get_rf_reg(btc, BTC_RF_B, 0x1, 0xfffff)));
	CL_PRINTF(cli_buf);

	u32tmp[0] = btc->btc_read_4byte(btc, 0x550);
	u8tmp[0] = btc->btc_read_1byte(btc, 0x522);
	u8tmp[1] = btc->btc_read_1byte(btc, 0x953);
	u8tmp[2] = btc->btc_read_1byte(btc, 0xc50);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = 0x%x/ 0x%x/ %s/ 0x%x",
		   "550/522/4-RxAGC/c50", u32tmp[0], u8tmp[0],
		   (u8tmp[1] & 0x2) ? "On" : "Off", u8tmp[2]);
	CL_PRINTF(cli_buf);

	fa_ofdm = btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_FA_OFDM);
	fa_cck = btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_FA_CCK);
	cca_ofdm = btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CCA_OFDM);
	cca_cck = btc->btc_phydm_query_PHY_counter(btc, PHYDM_INFO_CCA_CCK);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = 0x%x/ 0x%x/ 0x%x/ 0x%x",
		   "CCK-CCA/CCK-FA/OFDM-CCA/OFDM-FA", cca_cck, fa_cck, cca_ofdm,
		   fa_ofdm);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d/ %d/ %d",
		   "CRC_OK CCK/11g/11n/11ac",
		   coex_sta->cnt_wl_crc[BTC_WLCRC_11BOK],
		   coex_sta->cnt_wl_crc[BTC_WLCRC_11GOK],
		   coex_sta->cnt_wl_crc[BTC_WLCRC_11NOK],
		   coex_sta->cnt_wl_crc[BTC_WLCRC_11VHTOK]);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d/ %d/ %d",
		   "CRC_Err CCK/11g/11n/11ac",
		   coex_sta->cnt_wl_crc[BTC_WLCRC_11BERR],
		   coex_sta->cnt_wl_crc[BTC_WLCRC_11GERR],
		   coex_sta->cnt_wl_crc[BTC_WLCRC_11NERR],
		   coex_sta->cnt_wl_crc[BTC_WLCRC_11VHTERR]);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE,
		   "\r\n %-35s = %d/ %d/ %s-%d/ %d (Tx macid: %d)",
		   "Rate RxD/RxRTS/TxD/TxRetry_ratio",
		   coex_sta->wl_rx_rate, coex_sta->wl_rts_rx_rate,
		   (coex_sta->wl_tx_rate & 0x80 ? "SGI" : "LGI"),
		   coex_sta->wl_tx_rate & 0x7f,
		   coex_sta->wl_tx_retry_ratio,
		   coex_sta->wl_tx_macid);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %s/ %s/ %s/ %s/ %d",
		   "HiPr/ Locking/ warn/ Locked/ Noisy",
		   (coex_sta->wl_hi_pri_task1 ? "Yes" : "No"),
		   (coex_sta->wl_cck_lock ? "Yes" : "No"),
		   (coex_sta->wl_cck_lock_warn ? "Yes" : "No"),
		   (coex_sta->wl_cck_lock_ever ? "Yes" : "No"),
		   coex_sta->wl_noisy_level);
	CL_PRINTF(cli_buf);

	u8tmp[0] = btc->btc_read_1byte(btc, 0xf8e);
	u8tmp[1] = btc->btc_read_1byte(btc, 0xf8f);
	u8tmp[2] = btc->btc_read_1byte(btc, 0xd14);
	u8tmp[3] = btc->btc_read_1byte(btc, 0xd54);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d/ %d/ %d",
		   "EVM_A/ EVM_B/ SNR_A/ SNR_B",
		   (u8tmp[0] > 127 ? u8tmp[0] - 256 : u8tmp[0]),
		   (u8tmp[1] > 127 ? u8tmp[1] - 256 : u8tmp[1]),
		   (u8tmp[2] > 127 ? u8tmp[2] - 256 : u8tmp[2]),
		   (u8tmp[3] > 127 ? u8tmp[3] - 256 : u8tmp[3]));
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d",
		   "0x770(Hi-pri rx/tx)", coex_sta->hi_pri_rx,
		   coex_sta->hi_pri_tx);
	CL_PRINTF(cli_buf);

	CL_SPRINTF(cli_buf, BT_TMP_BUF_SIZE, "\r\n %-35s = %d/ %d %s",
		   "0x774(Lo-pri rx/tx)", coex_sta->lo_pri_rx,
		   coex_sta->lo_pri_tx, (bt_link_info->slave_role ?
		   "(Slave!!)" : (coex_sta->tdma_bt_autoslot_hang ?
		   "(auto-slot hang!!)" : "")));
	CL_PRINTF(cli_buf);

	btc->btc_disp_dbg_msg(btc, BTC_DBG_DISP_COEX_STATISTICS);

	coex_sta->cnt_wl[BTC_CNT_WL_COEXINFO1]++;

	if (coex_sta->cnt_wl[BTC_CNT_WL_COEXINFO1] % 5 == 0)
		coex_sta->cnt_bt[BTC_CNT_BT_POPEVENT] = 0;
}

void rtw_btc_ex_ips_notify(struct btc_coexist *btc, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;

	if (btc->manual_control || btc->stop_coex_dm)
		return;

	if (type == BTC_IPS_ENTER) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], IPS ENTER notify\n");
		BTC_TRACE(trace_buf);
		coex_sta->wl_under_ips = TRUE;

		/* Write WL "Active" in Score-board for LPS off */
		rtw_btc_write_scbd(btc, 0xffff, FALSE);

		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_WOFF);
		rtw_btc_action_coex_all_off(btc);
	} else if (type == BTC_IPS_LEAVE) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], IPS LEAVE notify\n");
		BTC_TRACE(trace_buf);
		rtw_btc_write_scbd(btc, BTC_SCBD_ACTIVE | BTC_SCBD_ONOFF, TRUE);

		/*leave IPS : run ini hw config (exclude wifi only)*/
		rtw_btc_init_hw_config(btc, FALSE, FALSE);
		/*sw all off*/
		rtw_btc_init_coex_dm(btc);

		rtw_btc_query_bt_info(btc);

		coex_sta->wl_under_ips = FALSE;
	}
}

void rtw_btc_ex_lps_notify(struct btc_coexist *btc, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;

	if (btc->manual_control || btc->stop_coex_dm)
		return;

	if (type == BTC_LPS_ENABLE) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], LPS ENABLE notify\n");
		BTC_TRACE(trace_buf);
		coex_sta->wl_under_lps = TRUE;

		if (coex_sta->wl_force_lps_ctrl) { /* LPS No-32K */
			/* Write WL "Active" in Score-board for PS-TDMA */
			rtw_btc_write_scbd(btc, BTC_SCBD_ACTIVE, TRUE);
		} else {
			/* Write WL "Non-Active" in Score-board for Native-PS */
			rtw_btc_write_scbd(btc, BTC_SCBD_ACTIVE, FALSE);

			rtw_btc_run_coex(btc, BTC_RSN_LPS);
		}
	} else if (type == BTC_LPS_DISABLE) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], LPS DISABLE notify\n");
		BTC_TRACE(trace_buf);
		coex_sta->wl_under_lps = FALSE;

		/* Write WL "Active" in Score-board for LPS off */
		rtw_btc_write_scbd(btc, BTC_SCBD_ACTIVE, TRUE);

		if (!coex_sta->wl_force_lps_ctrl)
			rtw_btc_query_bt_info(btc);
	}
}

void rtw_btc_ex_scan_notify(struct btc_coexist *btc, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	boolean wl_connected = FALSE;

	if (btc->manual_control || btc->stop_coex_dm)
		return;

	coex_sta->coex_freeze = FALSE;

	btc->btc_get(btc, BTC_GET_BL_WIFI_CONNECTED, &wl_connected);

	if (wl_connected)
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], ********** WL connected before SCAN\n");
	else
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], **********  WL is not connected before SCAN\n");

	BTC_TRACE(trace_buf);

	if (type != BTC_SCAN_FINISH) {
		rtw_btc_write_scbd(btc, BTC_SCBD_ACTIVE | BTC_SCBD_SCAN |
				   BTC_SCBD_ONOFF, TRUE);
	}

	if (type == BTC_SCAN_START_5G) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], SCAN START notify (5G)\n");
		BTC_TRACE(trace_buf);

		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_5G);
		rtw_btc_run_coex(btc, BTC_RSN_5GSCANSTART);
	} else if ((type == BTC_SCAN_START_2G) || (type == BTC_SCAN_START)) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], SCAN START notify (2G)\n");
		BTC_TRACE(trace_buf);

		if (!wl_connected)
			coex_sta->wl_hi_pri_task2 = TRUE;

		/* Force antenna setup for no scan result issue */
		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_2G);
		rtw_btc_run_coex(btc, BTC_RSN_2GSCANSTART);
	} else {
		btc->btc_get(btc, BTC_GET_U1_AP_NUM,
			     &coex_sta->cnt_wl[BTC_CNT_WL_SCANAP]);

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], SCAN FINISH notify (Scan-AP = %d)\n",
			    coex_sta->cnt_wl[BTC_CNT_WL_SCANAP]);
		BTC_TRACE(trace_buf);

		coex_sta->wl_hi_pri_task2 = FALSE;

		rtw_btc_run_coex(btc, BTC_RSN_SCANFINISH);
	}
}

void rtw_btc_ex_scan_notify_without_bt(struct btc_coexist *btc, u8 type)
{
}

void rtw_btc_ex_switchband_notify(struct btc_coexist *btc, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;

	if (btc->manual_control || btc->stop_coex_dm)
		return;

	if (type == BTC_SWITCH_TO_5G) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], switchband_notify --- BTC_SWITCH_TO_5G\n");
		BTC_TRACE(trace_buf);

		rtw_btc_run_coex(btc, BTC_RSN_5GSWITCHBAND);
	} else if (type == BTC_SWITCH_TO_24G_NOFORSCAN) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], switchband_notify --- BTC_SWITCH_TO_24G_NOFORSCAN\n");
		BTC_TRACE(trace_buf);

		rtw_btc_run_coex(btc, BTC_RSN_2GSWITCHBAND);
	} else {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], switchband_notify --- BTC_SWITCH_TO_2G\n");
		BTC_TRACE(trace_buf);

		rtw_btc_ex_scan_notify(btc, BTC_SCAN_START_2G);
	}
}

void rtw_btc_ex_switchband_notify_without_bt(struct btc_coexist *btc, u8 type)
{
}

void rtw_btc_ex_connect_notify(struct btc_coexist *btc, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;

	if (btc->manual_control || btc->stop_coex_dm)
		return;

	rtw_btc_write_scbd(btc, BTC_SCBD_ACTIVE | BTC_SCBD_SCAN |
			   BTC_SCBD_ONOFF, TRUE);

	if (type == BTC_ASSOCIATE_5G_START) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], CONNECT START notify (5G)\n");
		BTC_TRACE(trace_buf);

		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_5G);

		rtw_btc_run_coex(btc, BTC_RSN_5GCONSTART);
	} else if (type == BTC_ASSOCIATE_5G_FINISH) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], CONNECT FINISH notify (5G)\n");
		BTC_TRACE(trace_buf);

		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_5G);

		rtw_btc_run_coex(btc, BTC_RSN_5GCONFINISH);
	} else if (type == BTC_ASSOCIATE_START) {
		coex_sta->wl_hi_pri_task1 = TRUE;
		coex_sta->cnt_wl[BTC_CNT_WL_ARP] = 0;
		coex_sta->cnt_wl[BTC_CNT_WL_CONNPKT] = 2;

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], CONNECT START notify (2G)\n");
		BTC_TRACE(trace_buf);

		/* Force antenna setup for no scan result issue */
		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_2G);

		rtw_btc_run_coex(btc, BTC_RSN_2GCONSTART);

		/* To keep TDMA case during connect process,
		 * to avoid changed by Btinfo and runcoexmechanism
		 */
		coex_sta->coex_freeze = TRUE;
	} else {
		coex_sta->wl_hi_pri_task1 = FALSE;
		coex_sta->coex_freeze = FALSE;

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], CONNECT FINISH notify (2G)\n");
		BTC_TRACE(trace_buf);

		rtw_btc_run_coex(btc, BTC_RSN_2GCONFINISH);
	}
}

void rtw_btc_ex_media_status_notify(struct btc_coexist *btc, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	boolean wifi_under_b_mode = FALSE;

	if (btc->manual_control || btc->stop_coex_dm)
		return;

	if (type == BTC_MEDIA_CONNECT_5G) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], media_status_notify --- 5G\n");
		BTC_TRACE(trace_buf);

		rtw_btc_write_scbd(btc, BTC_SCBD_ACTIVE, TRUE);

		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_5G);

		rtw_btc_run_coex(btc, BTC_RSN_5GMEDIA);
	} else if (type == BTC_MEDIA_CONNECT) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], media_status_notify --- 2G\n");
		BTC_TRACE(trace_buf);

		rtw_btc_write_scbd(btc, BTC_SCBD_ACTIVE, TRUE);

		/* Force antenna setup for no scan result issue */
		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_2G);

		btc->btc_get(btc, BTC_GET_BL_WIFI_UNDER_B_MODE,
			     &wifi_under_b_mode);

		/* Set CCK Tx/Rx high Pri except 11b mode */
		if (wifi_under_b_mode) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], media status notity --- under b mode\n");
			BTC_TRACE(trace_buf);
			btc->btc_write_1byte(btc, 0x6cd, 0x00); /* CCK Tx */
			btc->btc_write_1byte(btc, 0x6cf, 0x00); /* CCK Rx */
		} else {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], media status notity --- under b mode\n");
			BTC_TRACE(trace_buf);
			btc->btc_write_1byte(btc, 0x6cd, 0x00); /* CCK Tx */
			btc->btc_write_1byte(btc, 0x6cf, 0x10); /* CCK Rx */
		}

		rtw_btc_run_coex(btc, BTC_RSN_2GMEDIA);
	} else {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], media disconnect notify\n");
		BTC_TRACE(trace_buf);
		coex_sta->cnt_wl[BTC_CNT_WL_ARP] = 0;

		rtw_btc_write_scbd(btc, BTC_SCBD_ACTIVE, FALSE);

		btc->btc_write_1byte(btc, 0x6cd, 0x0); /* CCK Tx */
		btc->btc_write_1byte(btc, 0x6cf, 0x0); /* CCK Rx */

		coex_sta->wl_cck_lock_ever = FALSE;
		coex_sta->wl_cck_lock_warn = FALSE;
		coex_sta->wl_cck_lock = FALSE;

		coex_sta->wl_cck_dead_lock_ap = FALSE;
		rtw_btc_run_coex(btc, BTC_RSN_MEDIADISCON);
	}

	btc->btc_get(btc, BTC_GET_U1_IOT_PEER, &coex_sta->wl_iot_peer);
	rtw_btc_update_wl_ch_info(btc, type);
}

void rtw_btc_ex_specific_packet_notify(struct btc_coexist *btc, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	boolean under_4way = FALSE;

	if (btc->manual_control || btc->stop_coex_dm)
		return;

	if (type & BTC_5G_BAND) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], 5g special packet notify\n");
		BTC_TRACE(trace_buf);

		rtw_btc_run_coex(btc, BTC_RSN_5GSPECIALPKT);
		return;
	}

	btc->btc_get(btc, BTC_GET_BL_WIFI_4_WAY_PROGRESS, &under_4way);

	if (under_4way) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], specific Packet ---- under_4way!!\n");
		BTC_TRACE(trace_buf);

		coex_sta->wl_hi_pri_task1 = TRUE;
		coex_sta->cnt_wl[BTC_CNT_WL_SPECPKT] = 2;
	} else if (type == BTC_PACKET_ARP) {
		coex_sta->cnt_wl[BTC_CNT_WL_ARP]++;

		if (coex_sta->wl_hi_pri_task1) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], specific Packet ARP notify -cnt = %d\n",
				    coex_sta->cnt_wl[BTC_CNT_WL_ARP]);
			BTC_TRACE(trace_buf);
		}
	} else {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], specific Packet DHCP or EAPOL notify [Type = %d]\n",
			    type);
		BTC_TRACE(trace_buf);

		coex_sta->wl_hi_pri_task1 = TRUE;
		coex_sta->cnt_wl[BTC_CNT_WL_SPECPKT] = 2;
	}

	if (coex_sta->wl_hi_pri_task1) {
		rtw_btc_write_scbd(btc, BTC_SCBD_SCAN, TRUE);
		rtw_btc_run_coex(btc, BTC_RSN_2GSPECIALPKT);
	}
}

void rtw_btc_ex_bt_info_notify(struct btc_coexist *btc, u8 *tmp_buf, u8 length)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_bt_link_info *bt_link_info = &btc->bt_link_info;
	u8 i, rsp_source = 0, type;
	boolean wl_connected = FALSE;

	rsp_source = tmp_buf[0] & 0xf;
	if (rsp_source >= BTC_BTINFO_SRC_MAX)
		rsp_source = BTC_BTINFO_SRC_WL_FW;
	coex_sta->cnt_bt_info_c2h[rsp_source]++;

	if (rsp_source == BTC_BTINFO_SRC_BT_IQK) {
		coex_sta->bt_iqk_state = tmp_buf[1];
		if (coex_sta->bt_iqk_state == 1)
			coex_sta->cnt_bt[BTC_CNT_BT_IQK]++;
		else if (coex_sta->bt_iqk_state == 2)
			coex_sta->cnt_bt[BTC_CNT_BT_IQKFAIL]++;

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT IQK by bt_info, data0 = 0x%02x\n",
			    tmp_buf[1]);
		BTC_TRACE(trace_buf);
		return;
	}

	if (rsp_source == BTC_BTINFO_SRC_BT_RSP ||
	    rsp_source == BTC_BTINFO_SRC_BT_ACT) {
		if (coex_sta->bt_disabled) {
			coex_sta->bt_disabled = FALSE;
			coex_sta->bt_reenable = TRUE;
			coex_sta->cnt_bt[BTC_CNT_BT_REENABLE] = 15;

			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], BT enable detected by bt_info\n");
			BTC_TRACE(trace_buf);
		}
	}

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], Bt_info[%d], len=%d, data=[", rsp_source,
		    length);
	BTC_TRACE(trace_buf);

	for (i = 0; i < length; i++) {
		if (i == length - 1 || i == BTC_BTINFO_LENGTH_MAX - 1)
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE, "0x%02x]\n",
				    tmp_buf[i]);
		else
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE, "0x%02x, ",
				    tmp_buf[i]);
		BTC_TRACE(trace_buf);

		if (i < BTC_BTINFO_LENGTH_MAX)
			coex_sta->bt_info_c2h[rsp_source][i] = tmp_buf[i];
		else
			break;
	}

	if (rsp_source == BTC_BTINFO_SRC_WL_FW) {
		rtw_btc_update_bt_link_info(btc);
		rtw_btc_run_coex(btc, BTC_RSN_BTINFO);
		return;
	}

	if (coex_sta->bt_info_c2h[rsp_source][1] == coex_sta->bt_info_lb2 &&
	    coex_sta->bt_info_c2h[rsp_source][2] == coex_sta->bt_info_lb3 &&
	    coex_sta->bt_info_c2h[rsp_source][3] == coex_sta->bt_info_hb0 &&
	    coex_sta->bt_info_c2h[rsp_source][4] == coex_sta->bt_info_hb1 &&
	    coex_sta->bt_info_c2h[rsp_source][5] == coex_sta->bt_info_hb2 &&
	    coex_sta->bt_info_c2h[rsp_source][6] == coex_sta->bt_info_hb3) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], Return because Btinfo duplicate!!\n");
		BTC_TRACE(trace_buf);
		return;
	}

	coex_sta->bt_info_lb2 = coex_sta->bt_info_c2h[rsp_source][1];
	coex_sta->bt_info_lb3 = coex_sta->bt_info_c2h[rsp_source][2];
	coex_sta->bt_info_hb0 = coex_sta->bt_info_c2h[rsp_source][3];
	coex_sta->bt_info_hb1 = coex_sta->bt_info_c2h[rsp_source][4];
	coex_sta->bt_info_hb2 = coex_sta->bt_info_c2h[rsp_source][5];
	coex_sta->bt_info_hb3 = coex_sta->bt_info_c2h[rsp_source][6];

	/* ========== BT info Low-Byte2 ========== */
	/* if 0xff, it means BT is under WHCK test */
	coex_sta->bt_whck_test = (coex_sta->bt_info_lb2 == 0xff);

	coex_sta->bt_inq_page = ((coex_sta->bt_info_lb2 & BIT(2)) == BIT(2));

	coex_sta->bt_acl_busy = ((coex_sta->bt_info_lb2 & BIT(3)) == BIT(3));

	/* ==========  BT info Low-Byte3 ========== */
	coex_sta->cnt_bt[BTC_CNT_BT_RETRY] = coex_sta->bt_info_lb3 & 0xf;

	if (coex_sta->cnt_bt[BTC_CNT_BT_RETRY] >= 1)
		coex_sta->cnt_bt[BTC_CNT_BT_POPEVENT]++;

	coex_sta->bt_fix_2M = ((coex_sta->bt_info_lb3 & BIT(4)) == BIT(4));

	coex_sta->bt_inq = ((coex_sta->bt_info_lb3 & BIT(5)) == BIT(5));

	if (coex_sta->bt_inq)
		coex_sta->cnt_bt[BTC_CNT_BT_INQ]++;

	coex_sta->bt_page = ((coex_sta->bt_info_lb3 & BIT(7)) == BIT(7));

	if (coex_sta->bt_page) {
		coex_sta->cnt_bt[BTC_CNT_BT_PAGE]++;

		if (coex_sta->wl_linkscan_proc ||
		    coex_sta->wl_hi_pri_task1 ||
		    coex_sta->wl_hi_pri_task2 || coex_sta->wl_gl_busy)
			rtw_btc_write_scbd(btc, BTC_SCBD_SCAN, TRUE);
		else
			rtw_btc_write_scbd(btc, BTC_SCBD_SCAN, FALSE);
	} else {
		rtw_btc_write_scbd(btc, BTC_SCBD_SCAN, FALSE);
	}

	/* ==========  BT info High-Byte0 ========== */
	/* unit: %, value-100 to translate to unit: dBm */
	if (btc->chip_type != BTC_CHIP_RTL8822C)
		coex_sta->bt_rssi = coex_sta->bt_info_hb0 * 2 + 10;
	else
		coex_sta->bt_rssi = coex_sta->bt_info_hb0 + 100;

	/* ==========  BT info High-Byte1 ========== */
	coex_sta->bt_ble_exist = ((coex_sta->bt_info_hb1 & BIT(0)) == BIT(0));

	if (coex_sta->bt_info_hb1 & BIT(1))
		coex_sta->cnt_bt[BTC_CNT_BT_REINIT]++;

	if ((coex_sta->bt_info_hb1 & BIT(2)) ||
	    (coex_sta->bt_page && coex_sta->cnt_wl[BTC_CNT_WL_PNPWAKEUP] > 0)) {
		coex_sta->cnt_bt[BTC_CNT_BT_SETUPLINK]++;
		coex_sta->bt_setup_link = TRUE;

		if (coex_sta->bt_reenable)
			coex_sta->cnt_bt[BTC_CNT_BT_RELINK] = 6;
		else
			coex_sta->cnt_bt[BTC_CNT_BT_RELINK] = 2;
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], Re-Link start in BT info!!\n");
		BTC_TRACE(trace_buf);
	}

	if (coex_sta->bt_info_hb1 & BIT(3))
		coex_sta->cnt_bt[BTC_CNT_BT_IGNWLANACT]++;

	coex_sta->bt_ble_voice = ((coex_sta->bt_info_hb1 & BIT(4)) == BIT(4));

	coex_sta->bt_ble_scan_en = ((coex_sta->bt_info_hb1 & BIT(5)) == BIT(5));

	if (coex_sta->bt_info_hb1 & BIT(6))
		coex_sta->cnt_bt[BTC_CNT_BT_ROLESWITCH]++;

	coex_sta->bt_multi_link = ((coex_sta->bt_info_hb1 & BIT(7)) == BIT(7));

	/* Here we need to resend some wifi info to BT */
	/* because bt is reset and loss of the info. */
	btc->btc_get(btc, BTC_GET_BL_WIFI_CONNECTED, &wl_connected);
	/*  Re-Init */
	if ((coex_sta->bt_info_hb1 & BIT(1))) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT ext info bit1 check, send wifi BW&Chnl to BT!!\n");
		BTC_TRACE(trace_buf);
		if (wl_connected)
			type = BTC_MEDIA_CONNECT;
		else
			type = BTC_MEDIA_DISCONNECT;
		rtw_btc_update_wl_ch_info(btc, type);
	}

	/* If Ignore_WLanAct && not SetUp_Link */
	if ((coex_sta->bt_info_hb1 & BIT(3)) &&
	    (!(coex_sta->bt_info_hb1 & BIT(2)))) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], BT ext info bit3 check, set BT NOT to ignore Wlan active!!\n");
		BTC_TRACE(trace_buf);
		rtw_btc_ignore_wlan_act(btc, FC_EXCU, FALSE);
	}

	/* ==========  BT info High-Byte2 ========== */
	coex_sta->bt_opp_exist = ((coex_sta->bt_info_hb2 & BIT(0)) == BIT(0));

	if (coex_sta->bt_info_hb2 & BIT(1))
		coex_sta->cnt_bt[BTC_CNT_BT_AFHUPDATE]++;

	bt_link_info->slave_role = ((coex_sta->bt_info_hb2 & BIT(3)) == BIT(3));

	coex_sta->bt_hid_slot = (coex_sta->bt_info_hb2 & 0x30) >> 4;

	coex_sta->bt_hid_pair_num = (coex_sta->bt_info_hb2 & 0xc0) >> 6;

	/* ==========  BT info High-Byte3 ========== */
	if ((coex_sta->bt_info_lb2 & 0x49) == 0x49)
		coex_sta->bt_a2dp_bitpool = (coex_sta->bt_info_hb3 & 0x7f);
	else
		coex_sta->bt_a2dp_bitpool = 0;

	coex_sta->bt_a2dp_sink = ((coex_sta->bt_info_hb3 & BIT(7)) == BIT(7));

	rtw_btc_update_bt_link_info(btc);
	rtw_btc_run_coex(btc, BTC_RSN_BTINFO);
}

void rtw_btc_ex_wl_fwdbginfo_notify(struct btc_coexist *btc, u8 *tmp_buf,
				    u8 length)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	u8 i = 0;
	static u8 tmp_buf_pre[10], cnt;
	u8 h2c_parameter[2] = {0};

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], WiFi Fw Dbg info = %d %d %d %d %d %d %d %d (len = %d)\n",
		    tmp_buf[0], tmp_buf[1], tmp_buf[2], tmp_buf[3], tmp_buf[4],
		    tmp_buf[5], tmp_buf[6], tmp_buf[7], length);
	BTC_TRACE(trace_buf);

	if (tmp_buf[0] == 0x8) {
		for (i = 1; i <= 7; i++) {
			coex_sta->wl_fw_dbg_info[i] =
				(tmp_buf[i] >= tmp_buf_pre[i]) ?
					(tmp_buf[i] - tmp_buf_pre[i]) :
					(255 - tmp_buf_pre[i] + tmp_buf[i]);

			tmp_buf_pre[i] = tmp_buf[i];
		}
	}

	if (!coex_sta->is_no_wl_5ms_extend && coex_sta->wl_force_lps_ctrl &&
	    !coex_sta->wl_cck_lock_ever) {
		if (coex_sta->wl_fw_dbg_info[7] <= 5)
			cnt++;
		else
			cnt = 0;

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], 5ms WL slot extend cnt = %d!!\n", cnt);
		BTC_TRACE(trace_buf);

		if (cnt == 7) {
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], set h2c 0x69 opcode 12 to turn off 5ms WL slot extend!!\n");
			BTC_TRACE(trace_buf);

			h2c_parameter[0] = 0xc;
			h2c_parameter[1] = 0x1;
			btc->btc_fill_h2c(btc, 0x69, 2, h2c_parameter);
			coex_sta->is_no_wl_5ms_extend = TRUE;
			cnt = 0;
		}
	}

	if (coex_sta->is_no_wl_5ms_extend && coex_sta->wl_cck_lock) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], set h2c 0x69 opcode 12 to turn on 5ms WL slot extend!!\n");
		BTC_TRACE(trace_buf);

		h2c_parameter[0] = 0xc;
		h2c_parameter[1] = 0x0;
		btc->btc_fill_h2c(btc, 0x69, 2, h2c_parameter);
		coex_sta->is_no_wl_5ms_extend = FALSE;
	}
}

void rtw_btc_ex_rx_rate_change_notify(struct btc_coexist *btc,
				      BOOLEAN is_data_frame, u8 btc_rate_id)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_coex_dm *coex_dm = &btc->coex_dm;
	BOOLEAN wl_connected = FALSE;

	btc->btc_get(btc, BTC_GET_BL_WIFI_CONNECTED, &wl_connected);

	if (is_data_frame) {
		coex_sta->wl_rx_rate = btc_rate_id;

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], rx_rate_change_notify data rate id = %d, RTS_Rate = %d\n",
			    coex_sta->wl_rx_rate, coex_sta->wl_rts_rx_rate);
		BTC_TRACE(trace_buf);
	} else {
		coex_sta->wl_rts_rx_rate = btc_rate_id;

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], rts_rate_change_notify RTS rate id = %d, RTS_Rate = %d\n",
			    coex_sta->wl_rts_rx_rate, coex_sta->wl_rts_rx_rate);
		BTC_TRACE(trace_buf);
	}

	if (wl_connected &&
	    (coex_dm->bt_status == BTC_BTSTATUS_ACL_BUSY ||
	     coex_dm->bt_status == BTC_BTSTATUS_ACL_SCO_BUSY ||
	     coex_dm->bt_status == BTC_BTSTATUS_SCO_BUSY)) {
		if (coex_sta->wl_rx_rate == BTC_CCK_5_5 ||
		    coex_sta->wl_rx_rate == BTC_OFDM_6 ||
		    coex_sta->wl_rx_rate == BTC_MCS_0) {
			coex_sta->wl_cck_lock_warn = TRUE;

			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], cck lock warning...\n");
			BTC_TRACE(trace_buf);
		} else if ((coex_sta->wl_rx_rate == BTC_CCK_1) ||
			   (coex_sta->wl_rx_rate == BTC_CCK_2) ||
			   (coex_sta->wl_rts_rx_rate == BTC_CCK_1) ||
			   (coex_sta->wl_rts_rx_rate == BTC_CCK_2)) {
			coex_sta->wl_cck_lock = TRUE;

			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], cck locking...\n");
			BTC_TRACE(trace_buf);
		} else {
			coex_sta->wl_cck_lock_warn = FALSE;
			coex_sta->wl_cck_lock = FALSE;

			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], cck unlock...\n");
			BTC_TRACE(trace_buf);
		}
	} else {
		if (coex_dm->bt_status == BTC_BTSTATUS_CON_IDLE ||
		    coex_dm->bt_status == BTC_BTSTATUS_NCON_IDLE) {
			coex_sta->wl_cck_lock_warn = FALSE;
			coex_sta->wl_cck_lock = FALSE;
		}
	}
}

void rtw_btc_ex_tx_rate_change_notify(struct btc_coexist *btc, u8 tx_rate,
				      u8 tx_retry_ratio, u8 macid)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], tx_rate_change_notify Tx_Rate = %d, Tx_Retry_Ratio = %d, macid =%d\n",
		    tx_rate, tx_retry_ratio, macid);
	BTC_TRACE(trace_buf);

	coex_sta->wl_tx_rate = tx_rate;
	coex_sta->wl_tx_retry_ratio = tx_retry_ratio;
	coex_sta->wl_tx_macid = macid;
}

void rtw_btc_ex_rf_status_notify(struct btc_coexist *btc, u8 type)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE, "[BTCoex], RF Status notify\n");
	BTC_TRACE(trace_buf);

	if (type == BTC_RF_ON) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RF is turned ON!!\n");
		BTC_TRACE(trace_buf);
		btc->stop_coex_dm = FALSE;
		coex_sta->wl_rf_state_off = FALSE;

	} else if (type == BTC_RF_OFF) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], RF is turned OFF!!\n");
		BTC_TRACE(trace_buf);

		rtw_btc_write_scbd(btc, 0xffff, FALSE);

		rtw_btc_tdma(btc, FC_EXCU, 0);

		rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_WOFF);
		rtw_btc_ignore_wlan_act(btc, FC_EXCU, TRUE);

		btc->stop_coex_dm = TRUE;
		coex_sta->wl_rf_state_off = TRUE;

		/* must place in the last step */
		rtw_btc_update_wl_ch_info(btc, BTC_MEDIA_DISCONNECT);
	}
}

void rtw_btc_ex_halt_notify(struct btc_coexist *btc)
{
	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE, "[BTCoex], Halt notify\n");
	BTC_TRACE(trace_buf);

	rtw_btc_ex_media_status_notify(btc, BTC_MEDIA_DISCONNECT);

	rtw_btc_ignore_wlan_act(btc, FC_EXCU, TRUE);

	rtw_btc_set_ant_path(btc, FC_EXCU, BTC_SET_ANT_WOFF);

	rtw_btc_write_scbd(btc, 0xffff, FALSE);

	btc->stop_coex_dm = TRUE;

	/* must place in the last step */
	rtw_btc_update_wl_ch_info(btc, BTC_MEDIA_DISCONNECT);
}

void rtw_btc_ex_pnp_notify(struct btc_coexist *btc, u8 pnp_state)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	struct btc_wifi_link_info_ext *link_info_ext = &btc->wifi_link_info_ext;
	u8 phase;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE, "[BTCoex], Pnp notify\n");
	BTC_TRACE(trace_buf);

	if (pnp_state == BTC_WIFI_PNP_SLEEP ||
	    pnp_state == BTC_WIFI_PNP_SLEEP_KEEP_ANT) {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], Pnp notify to SLEEP\n");
		BTC_TRACE(trace_buf);

		rtw_btc_write_scbd(btc, 0xffff, FALSE);

		if (pnp_state == BTC_WIFI_PNP_SLEEP_KEEP_ANT) {
			if (link_info_ext->is_all_under_5g)
				phase = BTC_SET_ANT_5G;
			else
				phase = BTC_SET_ANT_2G;
		} else {
			phase = BTC_SET_ANT_WOFF;
		}
		rtw_btc_set_ant_path(btc, FC_EXCU, phase);

		btc->stop_coex_dm = TRUE;
	} else {
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], Pnp notify to WAKE UP\n");
		BTC_TRACE(trace_buf);
		coex_sta->cnt_wl[BTC_CNT_WL_PNPWAKEUP] = 3;

		/*WoWLAN*/
		if (coex_sta->wl_pnp_state_pre == BTC_WIFI_PNP_SLEEP_KEEP_ANT ||
		    pnp_state == BTC_WIFI_PNP_WOWLAN) {
			coex_sta->coex_running = TRUE;
			btc->stop_coex_dm = FALSE;
			rtw_btc_run_coex(btc, BTC_RSN_PNP);
		}
	}

	coex_sta->wl_pnp_state_pre = pnp_state;
}

void rtw_btc_ex_coex_dm_reset(struct btc_coexist *btc)
{
	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], ***** Coex DM Reset\n");
	BTC_TRACE(trace_buf);

	rtw_btc_init_hw_config(btc, FALSE, FALSE);
	rtw_btc_init_coex_dm(btc);
}

void rtw_btc_ex_periodical(struct btc_coexist *btc)
{
	struct btc_coex_sta *coex_sta = &btc->coex_sta;
	boolean bt_relink_finish = FALSE, is_defreeze = FALSE;

	BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
		    "[BTCoex], ============== Periodical ==============\n");
	BTC_TRACE(trace_buf);

	if (!btc->auto_report)
		rtw_btc_query_bt_info(btc);

	rtw_btc_monitor_bt_ctr(btc);
	rtw_btc_monitor_wl_ctr(btc);
	rtw_btc_update_wl_link_info(btc, BTC_RSN_PERIODICAL);
	rtw_btc_monitor_bt_enable(btc);

	if (coex_sta->cnt_bt[BTC_CNT_BT_RELINK] > 0) {
		coex_sta->cnt_bt[BTC_CNT_BT_RELINK]--;
		if (coex_sta->cnt_bt[BTC_CNT_BT_RELINK] == 0) {
			coex_sta->bt_setup_link = FALSE;
			bt_relink_finish = TRUE;
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], Re-Link stop in Periodical!!\n");
			BTC_TRACE(trace_buf);
		}
	}

	if (coex_sta->coex_freeze) {
		coex_sta->coex_freeze_cnt++;

		if (coex_sta->coex_freeze_cnt >= 5) {
			coex_sta->coex_freeze_cnt = 0;
			coex_sta->coex_freeze = FALSE;
			is_defreeze = TRUE;
		}
	} else {
		coex_sta->coex_freeze_cnt = 0;
	}

	/* for 4-way, DHCP, EAPOL packet */
	if (coex_sta->cnt_wl[BTC_CNT_WL_SPECPKT] > 0) {
		coex_sta->cnt_wl[BTC_CNT_WL_SPECPKT]--;

		if (!coex_sta->coex_freeze &&
		    coex_sta->cnt_wl[BTC_CNT_WL_SPECPKT] == 0)
			coex_sta->wl_hi_pri_task1 = FALSE;

		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], Hi-Pri Task1 = %s\n",
			    (coex_sta->wl_hi_pri_task1 ? "Yes" : "No"));
		BTC_TRACE(trace_buf);
	}

	/*for A2DP glitch during connecting AP*/
	if (coex_sta->cnt_wl[BTC_CNT_WL_CONNPKT] > 0)
		coex_sta->cnt_wl[BTC_CNT_WL_CONNPKT]--;

	if (coex_sta->cnt_wl[BTC_CNT_WL_PNPWAKEUP] > 0) {
		coex_sta->cnt_wl[BTC_CNT_WL_PNPWAKEUP]--;
		BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
			    "[BTCoex], downcnt_wl_pnp_wakeup = %d!!\n",
			    coex_sta->cnt_wl[BTC_CNT_WL_PNPWAKEUP]);
		BTC_TRACE(trace_buf);
	}

	if (coex_sta->cnt_bt[BTC_CNT_BT_REENABLE] > 0) {
		coex_sta->cnt_bt[BTC_CNT_BT_REENABLE]--;
		if (coex_sta->cnt_bt[BTC_CNT_BT_REENABLE] == 0) {
			coex_sta->bt_reenable = FALSE;
			BTC_SPRINTF(trace_buf, BT_TMP_BUF_SIZE,
				    "[BTCoex], BT renable 30s finish!!\n");
			BTC_TRACE(trace_buf);
		}
	}

	if (rtw_btc_moniter_wlbt_status(btc) || bt_relink_finish ||
	    coex_sta->wl_ps_state_fail || is_defreeze)
		rtw_btc_run_coex(btc, BTC_RSN_PERIODICAL);
}

void rtw_btc_ex_dbg_control(struct btc_coexist *btc, u8 op_code, u8 op_len,
			    u8 *pdata)
{
}
#endif
 /* #if (BT_SUPPORT == 1 && COEX_SUPPORT == 1) */
