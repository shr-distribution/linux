// SPDX-License-Identifier: BSD-2-Clause
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

/*******************************************************************************
 *                         C O M P I L E R   F L A G S
 *******************************************************************************
 */

/*******************************************************************************
 *                    E X T E R N A L   R E F E R E N C E S
 *******************************************************************************
 */
#include "precomp.h"

#if (CFG_SUPPORT_RTT == 1)
/*******************************************************************************
 *                              C O N S T A N T S
 *******************************************************************************
 */

/*******************************************************************************
 *                             D A T A   T Y P E S
 *******************************************************************************
 */

/*******************************************************************************
 *                            P U B L I C   D A T A
 *******************************************************************************
 */

/*******************************************************************************
 *                           P R I V A T E   D A T A
 *******************************************************************************
 */

/*******************************************************************************
 *                                 M A C R O S
 *******************************************************************************
 */

/*******************************************************************************
 *                   F U N C T I O N   D E C L A R A T I O N S
 *******************************************************************************
 */
static void rttRequestDoneTimeOut(struct ADAPTER *prAdapter,
			unsigned long ulParam);
static void rttContRequestTimeOut(struct ADAPTER *prAdapter,
			unsigned long ulParam);
static void rttFreeAllResults(struct RTT_INFO *prRttInfo);
static void rttUpdateStatus(struct ADAPTER *prAdapter,
			uint8_t ucBssIndex, struct CMD_RTT_REQUEST *prCmd);
static void rttActiveNetwork(struct ADAPTER *prAdapter,
			uint8_t ucBssIndex, uint8_t active);
static uint32_t rttAddPeerStaRec(struct ADAPTER *prAdapter,
			uint8_t ucBssIndex, struct BSS_DESC *prBssDesc);
static uint32_t rttRemovePeerStaRec(struct ADAPTER *prAdapter);

/*******************************************************************************
 *                              F U N C T I O N S
 *******************************************************************************
 */
static void rttRequestDoneTimeOut(struct ADAPTER *prAdapter,
					  unsigned long ulParam)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);
	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return;
	}

	/* Stop RTT since timeout */
	if (rttInfo->ucState == RTT_STATE_START)
		rttEventDone(prAdapter, NULL);
}

static void rttContRequestTimeOut(struct ADAPTER *prAdapter,
					  unsigned long ulParam)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);
	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return;
	}

	/* No continuous RTT requests */
	rttInfo->fgIsContRunning = FALSE;
}

static void rttFreeAllResults(struct RTT_INFO *prRttInfo)
{
	struct RTT_RESULT_ENTRY *entry;

	while (!LINK_IS_EMPTY(&prRttInfo->rResultList)) {
		LINK_REMOVE_HEAD(&prRttInfo->rResultList,
			entry, struct RTT_RESULT_ENTRY*);
		kalMemFree(entry, VIR_MEM_TYPE,
			sizeof(struct RTT_RESULT_ENTRY) +
			entry->u2IELen);
	}
}

static void rttUpdateStatus(struct ADAPTER *prAdapter,
	uint8_t ucBssIndex, struct CMD_RTT_REQUEST *prCmd)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);

	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return;
	}

	rttInfo->ucBssIndex = ucBssIndex;

	if (prCmd && prCmd->fgEnable) { /* Request Start RTT */
		rttInfo->eRttPeerType = prCmd->arRttConfigs[0].ePeer;
		rttInfo->ucSeqNum = prCmd->ucSeqNum;
		rttInfo->fgIsRunning = true;
		rttInfo->fgIsContRunning = true;
		rttInfo->ucState = RTT_STATE_START;
		cnmTimerStartTimer(prAdapter,
			&rttInfo->rRttDoneTimer,
			SEC_TO_MSEC(RTT_REQUEST_DONE_TIMEOUT_SEC));
		cnmTimerStartTimer(prAdapter,
			&rttInfo->rRttContTimer,
			SEC_TO_MSEC(RTT_REQUEST_CONT_TIMEOUT_SEC));
	} else {
		/* Stop RTT: Cancel Request, Event Done or Timeout */
		rttInfo->fgIsRunning = false;
		rttInfo->ucState = RTT_STATE_IDLE;
		cnmTimerStopTimer(prAdapter, &rttInfo->rRttDoneTimer);
		rttRemovePeerStaRec(prAdapter);
		rttFreeAllResults(rttInfo);
		rttActiveNetwork(prAdapter, ucBssIndex, false);
	}
}

static void rttActiveNetwork(struct ADAPTER *prAdapter,
			    uint8_t ucBssIndex, uint8_t active)
{
	struct BSS_INFO *prBssInfo;

	prBssInfo = GET_BSS_INFO_BY_INDEX(prAdapter, ucBssIndex);

	if (active) {
		SET_NET_ACTIVE(prAdapter, ucBssIndex);
		nicActivateNetwork(prAdapter, ucBssIndex);
	} else if (prBssInfo->eConnectionState
			== MEDIA_STATE_DISCONNECTED) {
		/* Deactivate network when not connected */
		UNSET_NET_ACTIVE(prAdapter, ucBssIndex);
		nicDeactivateNetwork(prAdapter, ucBssIndex);
	}
}

/* For RTT_PEER_AP, add StaRec if peer is un-assoicated */
static uint32_t rttAddPeerStaRec(struct ADAPTER *prAdapter,
			uint8_t ucBssIndex,
			struct BSS_DESC *prBssDesc)
{
	struct STA_RECORD *prStaRec, *prStaRecOfAp;
	struct BSS_INFO *prBssInfo;

	prStaRec = cnmGetStaRecByAddress(prAdapter,
				ucBssIndex,
				prBssDesc->aucSrcAddr);

	/* Create Tmp StaRec if RTT with un-associated AP */
	if (prStaRec == NULL) {
		prBssInfo = GET_BSS_INFO_BY_INDEX(prAdapter, ucBssIndex);
		if (prBssInfo == NULL) {
			DBGLOG(RTT, ERROR,
				"prBssInfo %d is NULL!\n", ucBssIndex);
			return WLAN_STATUS_FAILURE;
		}

		prStaRec = bssCreateStaRecFromBssDesc(prAdapter,
					STA_TYPE_LEGACY_AP,
					ucBssIndex,
					prBssDesc);
		if (prStaRec == NULL) {
			DBGLOG(RTT, ERROR, "Create StaRec fail\n");
			return WLAN_STATUS_RESOURCES;
		}

		prStaRec->eStaSubtype = STA_SUBTYPE_RTT;
		prStaRec->ucBssIndex = ucBssIndex;

		/* init the prStaRec */
		/* prStaRec will be zero first in cnmStaRecAlloc() */
		COPY_MAC_ADDR(prStaRec->aucMacAddr, prBssDesc->aucSrcAddr);
		prStaRec->u2BSSBasicRateSet = prBssInfo->u2BSSBasicRateSet;
		prStaRec->ucDesiredPhyTypeSet =
			prAdapter->rWifiVar.ucAvailablePhyTypeSet;
		prStaRec->u2DesiredNonHTRateSet =
			prAdapter->rWifiVar.ucAvailablePhyTypeSet;
		prStaRec->u2OperationalRateSet =
			prBssInfo->u2OperationalRateSet;
		/* In case BSS is not connected with any AP. There is no
		 * PhyTypeSet in BSSInfo. Hence, we should not overwrite
		 * PhyTypeSet in StaRec which is obtained from BSS desc.
		 */
		//prStaRec->ucPhyTypeSet = prBssInfo->ucPhyTypeSet;
		prStaRec->eStaType = STA_TYPE_LEGACY_AP;

		/* align setting with AP */
		prStaRecOfAp = prBssInfo->prStaRecOfAP;
		if (prStaRecOfAp) {
			prStaRec->u2DesiredNonHTRateSet =
				prStaRecOfAp->u2DesiredNonHTRateSet;
		}

		/* Init lowest rate to prevent CCK in 5G band */
		nicTxUpdateStaRecDefaultRate(prAdapter, prStaRec);
		/* Update StaRec to State1 */
		cnmStaRecChangeState(prAdapter, prStaRec, STA_STATE_1);
	}

	if (prStaRec) {
		DBGLOG(RTT, INFO,
			"RTT w/ %s AP " MACSTR ", StaRecIdx=%d, WlanIdx=%d\n",
			prStaRec->ucStaState == STA_STATE_1 ?
			"un-associated" : "associated",
			MAC2STR(prBssDesc->aucSrcAddr),
			prStaRec->ucIndex,
			prStaRec->ucWlanIndex);
	} else {
		DBGLOG(RTT, ERROR,
			"Cannot allocate StaRec for " MACSTR "\n",
			MAC2STR(prBssDesc->aucSrcAddr));

		return WLAN_STATUS_RESOURCES;
	}

	return WLAN_STATUS_SUCCESS;
}

/* For RTT_PEER_AP, remove un-assoicated peer StaRec */
static uint32_t rttRemovePeerStaRec(struct ADAPTER *prAdapter)
{
	struct RTT_RESULT_ENTRY *entry;
	struct STA_RECORD *prStaRec, *prStaRecOfAp;
	struct BSS_INFO *prBssInfo;
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);

	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL!\n");
		return WLAN_STATUS_FAILURE;
	}

	prBssInfo = GET_BSS_INFO_BY_INDEX(prAdapter, rttInfo->ucBssIndex);
	if (prBssInfo == NULL) {
		DBGLOG(RTT, ERROR,
			"prBssInfo %d is NULL!\n", rttInfo->ucBssIndex);
		return WLAN_STATUS_FAILURE;
	}

	prStaRecOfAp = prBssInfo->prStaRecOfAP;

	LINK_FOR_EACH_ENTRY(entry, &rttInfo->rResultList, rLinkEntry,
				struct RTT_RESULT_ENTRY) {

		if (!entry)
			break;

		prStaRec = cnmGetStaRecByAddress(prAdapter,
				rttInfo->ucBssIndex,
				entry->rResult.aucMacAddr);

		if (prStaRec) {
			if (prStaRecOfAp &&
				EQUAL_MAC_ADDR(prStaRec->aucMacAddr,
					prStaRecOfAp->aucMacAddr)) {
				/* assoicated AP, do not free it */
				continue;
			} else {
				/* Free StaRec for un-assoicated AP */
				DBGLOG(RTT, INFO,
				"Free StaRec for un-assoic AP " MACSTR "\n",
				MAC2STR(entry->rResult.aucMacAddr));

				cnmStaRecFree(prAdapter, prStaRec);
			}
		}
	}

	return WLAN_STATUS_SUCCESS;
}

struct RTT_INFO *rttGetInfo(struct ADAPTER *prAdapter)
{
	if (prAdapter)
		return &(prAdapter->rWifiVar.rRttInfo);
	else
		return NULL;
}

/* Initialize RTT_INFO */
void rttInit(struct ADAPTER *prAdapter)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);

	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return;
	}

	rttInfo->ucBssIndex = AIS_DEFAULT_INDEX;
	rttInfo->fgIsRunning = false;
	rttInfo->fgIsContRunning = false;
	rttInfo->ucSeqNum = 0;
	rttInfo->ucState = RTT_STATE_IDLE;
	rttInfo->eRttPeerType = RTT_PEER_AP;

	cnmTimerInitTimer(prAdapter,
		  &rttInfo->rRttDoneTimer,
		  (PFN_MGMT_TIMEOUT_FUNC) rttRequestDoneTimeOut,
		  (uintptr_t)NULL, TIMER_WAKELOCK_AUTO);
	cnmTimerInitTimer(prAdapter,
		  &rttInfo->rRttContTimer,
		  (PFN_MGMT_TIMEOUT_FUNC) rttContRequestTimeOut,
		  (uintptr_t)NULL, TIMER_WAKELOCK_AUTO);

	LINK_INITIALIZE(&rttInfo->rResultList);
}

void rttUninit(struct ADAPTER *prAdapter)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);

	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return;
	}

	rttFreeAllResults(rttInfo);
	rttInfo->fgIsRunning = false;
	rttInfo->fgIsContRunning = false;
	rttInfo->ucState = RTT_STATE_IDLE;

	if (timerPendingTimer(&rttInfo->rRttDoneTimer))
		cnmTimerStopTimer(prAdapter, &rttInfo->rRttDoneTimer);

	if (timerPendingTimer(&rttInfo->rRttContTimer))
		cnmTimerStopTimer(prAdapter, &rttInfo->rRttContTimer);
}

uint8_t rttIsRunning(struct ADAPTER *prAdapter)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);

	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return FALSE;
	}
	DBGLOG(RTT, INFO, "Running = %d\n",
		rttInfo->fgIsContRunning);

	return rttInfo->fgIsContRunning;
}

/* Transfer BW type */
uint8_t rttBwToBssBw(uint8_t ucRttBw)
{
	uint8_t ucBssBw = WIFI_CHAN_WIDTH_20;

	switch (ucRttBw) {
	case WIFI_RTT_BW_5:
	case WIFI_RTT_BW_10:
	case WIFI_RTT_BW_20:
		ucBssBw = WIFI_CHAN_WIDTH_20;
		break;
	case WIFI_RTT_BW_40:
		ucBssBw = WIFI_CHAN_WIDTH_40;
		break;
	case WIFI_RTT_BW_80:
		ucBssBw = WIFI_CHAN_WIDTH_80;
		break;
	case WIFI_RTT_BW_160:
		ucBssBw = WIFI_CHAN_WIDTH_160;
		break;
	default:
		ucBssBw = WIFI_CHAN_WIDTH_20;
		break;
	}

	return ucBssBw;
}

uint8_t rttBssBwToRttBw(uint8_t ucBssBw)
{
	uint8_t ucRttBw = WIFI_RTT_BW_20;

	switch (ucBssBw) {
	case WIFI_CHAN_WIDTH_20:
		ucRttBw = WIFI_RTT_BW_20;
		break;
	case WIFI_CHAN_WIDTH_40:
		ucRttBw = WIFI_RTT_BW_40;
		break;
	case WIFI_CHAN_WIDTH_80:
		ucRttBw = WIFI_RTT_BW_80;
		break;
	case WIFI_CHAN_WIDTH_160:
		ucRttBw = WIFI_RTT_BW_160;
		break;
	default:
		ucRttBw = WIFI_RTT_BW_20;
		break;
	}

	return ucRttBw;
}

uint8_t rttMaxBwToRttBw(uint8_t ucMaxBw)
{
	uint8_t ucRttBw = WIFI_RTT_BW_20;

	switch (ucMaxBw) {
	case MAX_BW_20MHZ:
		ucRttBw = WIFI_RTT_BW_20;
		break;
	case MAX_BW_40MHZ:
		ucRttBw = WIFI_RTT_BW_40;
		break;
	case MAX_BW_80MHZ:
		ucRttBw = WIFI_RTT_BW_80;
		break;
	case MAX_BW_160MHZ:
		ucRttBw = WIFI_RTT_BW_160;
		break;
	default:
		ucRttBw = WIFI_RTT_BW_20;
		break;
	}

	return ucRttBw;
}

uint8_t rttRttBwToMaxBw(uint8_t ucRttBw)
{
	uint8_t ucMaxBw = MAX_BW_20MHZ;

	switch (ucRttBw) {
	case WIFI_RTT_BW_5:
	case WIFI_RTT_BW_10:
	case WIFI_RTT_BW_20:
		ucMaxBw = MAX_BW_20MHZ;
		break;
	case WIFI_RTT_BW_40:
		ucMaxBw = MAX_BW_40MHZ;
		break;
	case WIFI_RTT_BW_80:
		ucMaxBw = MAX_BW_80MHZ;
		break;
	case WIFI_RTT_BW_160:
		ucMaxBw = MAX_BW_160MHZ;
		break;
	default:
		ucMaxBw = MAX_BW_20MHZ;
		break;
	}

	return ucMaxBw;
}

uint8_t rttReviseBw(struct ADAPTER *prAdapter,
			uint8_t ucBssIndex,
			struct BSS_DESC *prBssDesc,
			uint8_t ucRttBwIn)
{
	struct BSS_INFO *prBssInfo;
	uint8_t ucMaxBssBw = MAX_BW_20MHZ;
	uint8_t ucRttMaxBw = WIFI_RTT_BW_20;
	uint8_t ucRttBwOut = ucRttBwIn;

	prBssInfo = GET_BSS_INFO_BY_INDEX(prAdapter, ucBssIndex);
	if (prBssInfo && prBssDesc) {
		ucMaxBssBw = cnmGetBssBandBw(prAdapter,
			prBssInfo, prBssDesc->eBand);
		ucRttMaxBw = rttMaxBwToRttBw(ucMaxBssBw);

		if (ucRttBwIn > ucRttMaxBw) {
			ucRttBwOut = ucRttMaxBw;
			DBGLOG(RTT, INFO,
				"Convert RTT BW from %d to %d\n",
				ucRttBwIn, ucRttBwOut);
		}
	}

	return ucRttBwOut;
}

/* Handle RTT Request */
uint32_t rttSendCmd(struct ADAPTER *prAdapter,
	uint8_t ucBssIndex,
	struct CMD_RTT_REQUEST *cmd)
{
	uint32_t status;
	uint32_t u4CmdBufLen = 0;
	uint8_t i;
	struct CMD_LOC_REQ *prLocReq = NULL;
	struct LOC_CMD_RANGE_REQUEST_MC *prRttReqInfo = NULL;

	if (!cmd) {
		DBGLOG(RTT, ERROR, "CMD is NULL\n");
		return WLAN_STATUS_FAILURE;
	}
	u4CmdBufLen = sizeof(struct CMD_LOC_REQ);
	if (cmd->arRttConfigs[0].eType == RTT_TYPE_2_SIDED_11MC) {
		if (cmd->arRttConfigs[0].ePeer == RTT_PEER_AP) {
			u4CmdBufLen +=
				sizeof(struct LOC_CMD_RANGE_REQUEST_MC);
		} else if (cmd->arRttConfigs[0].ePeer == RTT_PEER_STA) {
			/* RTT TODO for rSTA */
		} else {
			DBGLOG(RTT, ERROR, "Not support P2P or NAN Ranging.\n");
			return WLAN_STATUS_INVALID_DATA;
		}
	} else {
		DBGLOG(RTT, ERROR, "Not support AZ or One Sized Ranging.\n");
		return WLAN_STATUS_FAILURE;
	}

	prLocReq = (struct CMD_LOC_REQ *)
		cnmMemAlloc(prAdapter, RAM_TYPE_BUF, u4CmdBufLen);
	if (prLocReq == NULL) {
		DBGLOG(RTT, ERROR, "Request prLocReq Mem fail.\n");
		return WLAN_STATUS_FAILURE;
	}
	prRttReqInfo = (struct LOC_CMD_RANGE_REQUEST_MC *) prLocReq->aucBody;

	if (cmd->arRttConfigs[0].eType == RTT_TYPE_2_SIDED_11MC) {
		if (cmd->arRttConfigs[0].ePeer == RTT_PEER_AP)
			prLocReq->ucSubCmdId = CMD_LOC_RANGE_MC_ISTA;
		else if (cmd->arRttConfigs[0].ePeer == RTT_PEER_STA)
			prLocReq->ucSubCmdId = CMD_LOC_RANGE_MC_RSTA;
	}
	prRttReqInfo->ucSeqNum = cmd->ucSeqNum;
	prRttReqInfo->fgEnable = cmd->fgEnable;
	prRttReqInfo->ucConfigNum = cmd->ucConfigNum;

	for (i = 0; i < cmd->ucConfigNum; i++) {
		kalMemCopy(&prRttReqInfo->arRttConfigs[i],
			&cmd->arRttConfigs[i],
			sizeof(struct RTT_CONFIG));
	}

	status = wlanSendSetQueryCmd(prAdapter,
			CMD_ID_LOCATION,
			TRUE,
			FALSE,
			FALSE,
			nicCmdEventSetCommon,
			nicOidCmdTimeoutCommon,
			u4CmdBufLen,
			(uint8_t *) prLocReq, NULL, 0);

	cnmMemFree(prAdapter, prLocReq);

	if (status != WLAN_STATUS_FAILURE) {
		/* send cmd to FW successfully, update status */
		rttUpdateStatus(prAdapter, ucBssIndex, cmd);
		return WLAN_STATUS_SUCCESS;
	}

	return WLAN_STATUS_FAILURE;
}

uint32_t rttStartRttRequest(struct ADAPTER *prAdapter,
			 struct PARAM_RTT_REQUEST *prRequest,
			 uint8_t ucBssIndex)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);
	struct BSS_DESC *bss = NULL;
	struct CMD_RTT_REQUEST *cmd;
	uint8_t i, active;
	uint8_t ucMaxBw;
	uint32_t status = WLAN_STATUS_SUCCESS;
	uint32_t sz = sizeof(struct CMD_RTT_REQUEST);
	enum ENUM_BAND eBand;
	enum ENUM_CHNL_EXT eSco;
	struct SCAN_INFO *prScanInfo;

	cmd = (struct CMD_RTT_REQUEST *)
		cnmMemAlloc(prAdapter, RAM_TYPE_BUF, sz);
	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return WLAN_STATUS_FAILURE;
	}
	if (!cmd)
		return WLAN_STATUS_RESOURCES;

	/* Workaround: Abort scan before doing RTT */
	prScanInfo = &(prAdapter->rWifiVar.rScanInfo);

	if (prScanInfo->eCurrentState == SCAN_STATE_SCANNING)
		aisFsmStateAbort_SCAN(prAdapter, ucBssIndex);

	active = IS_NET_ACTIVE(prAdapter, ucBssIndex);
	if (!active)
		rttActiveNetwork(prAdapter, ucBssIndex, true);

	/* Create RTT Request to start ranging */
	kalMemZero(cmd, sizeof(struct CMD_RTT_REQUEST));
	cmd->ucSeqNum = rttInfo->ucSeqNum + 1;
	cmd->fgEnable = true;
	cmd->ucConfigNum = 0;

	for (i = 0; i < prRequest->ucConfigNum; i++) {
		struct RTT_CONFIG *rc = &prRequest->arRttConfigs[i];
		struct RTT_CONFIG *tc = NULL;

		if (rc->ePeer == RTT_PEER_AP) {
			bss = scanSearchBssDescByBssid(prAdapter, rc->aucAddr);

			if (bss) {
				status = rttAddPeerStaRec(prAdapter,
					ucBssIndex, bss);
				if (status != WLAN_STATUS_SUCCESS)
					goto fail;
			} else {
				DBGLOG(RTT, ERROR,
					"" MACSTR " is not in scan result\n",
					MAC2STR(rc->aucAddr));
				status =  WLAN_STATUS_FAILURE;
				goto fail;
			}
		} else if (rc->ePeer == RTT_PEER_STA) {
			/* RTT TODO */
		}

		tc = &cmd->arRttConfigs[cmd->ucConfigNum++];
		COPY_MAC_ADDR(tc->aucAddr, rc->aucAddr);
		tc->eType = rc->eType;
		tc->ePeer = rc->ePeer;
		tc->rChannel = rc->rChannel;
		tc->u2BurstPeriod = rc->u2BurstPeriod;
		tc->u2NumBurstExponent = rc->u2NumBurstExponent;
		tc->u2PreferencePartialTsfTimer =
			rc->u2PreferencePartialTsfTimer;
		tc->ucNumFramesPerBurst = rc->ucNumFramesPerBurst;
		tc->ucNumRetriesPerRttFrame = rc->ucNumRetriesPerRttFrame;
		tc->ucNumRetriesPerFtmr = rc->ucNumRetriesPerFtmr;
		tc->ucLciRequest = rc->ucLciRequest;
		tc->ucLcrRequest = rc->ucLcrRequest;
		tc->ucBurstDuration = rc->ucBurstDuration;
		tc->ePreamble = rc->ePreamble;
		tc->eBw = rttReviseBw(prAdapter, ucBssIndex,
				bss, rc->eBw);
		/* internal data for channel request */
		cnmFreqToChnl(tc->rChannel.center_freq,
			&tc->ucPrimaryChannel, &eBand);
		tc->eBand = (uint8_t) eBand;
		tc->eChannelWidth = cnmChannelWidthToCnmChBw(
			tc->rChannel.width);
		ucMaxBw = rttRttBwToMaxBw(rc->eBw);
		eSco = nicGetSco(prAdapter, tc->eBand, tc->ucPrimaryChannel);
		tc->ucS1 = nicGetS1(tc->eBand,
			tc->ucPrimaryChannel, eSco, ucMaxBw);
		tc->ucS2 = nicGetS2(tc->eBand, tc->ucPrimaryChannel,
			rlmGetBssOpBwByChannelWidth(eSco, tc->eChannelWidth));
		tc->ucBssIndex = ucBssIndex;
		tc->eEventType = rc->eEventType;
		tc->ucASAP = rc->ucASAP;
		tc->ucFtmMinDeltaTime = rc->ucFtmMinDeltaTime;
	}
	status = rttSendCmd(prAdapter, ucBssIndex, cmd);

fail:
	if (status != WLAN_STATUS_SUCCESS) {
		DBGLOG(RTT, ERROR,
		"Fail to send cmd, restore active network");
		if (!active)
			rttActiveNetwork(prAdapter, ucBssIndex, false);
		/* RTT TODO: status to Idle if send cmd fail? */
	}

	cnmMemFree(prAdapter, (void *) cmd);
	DBGLOG(RTT, INFO,
		"bssIndex=%d, status=%d, seq=%d",
		ucBssIndex, status, rttInfo->ucSeqNum);

	return status;
}

uint32_t rttCancelRttRequest(struct ADAPTER *prAdapter,
		struct PARAM_RTT_REQUEST *prRequest)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);
	struct CMD_RTT_REQUEST *cmd;
	uint32_t status;
	uint32_t sz = sizeof(struct CMD_RTT_REQUEST);

	cmd = (struct CMD_RTT_REQUEST *)
			cnmMemAlloc(prAdapter, RAM_TYPE_BUF, sz);
	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return WLAN_STATUS_FAILURE;
	}
	if (!cmd)
		return WLAN_STATUS_RESOURCES;

	cmd->ucSeqNum = rttInfo->ucSeqNum;
	cmd->fgEnable = false;
	status = rttSendCmd(prAdapter, rttInfo->ucBssIndex, cmd);
	cnmMemFree(prAdapter, (void *) cmd);
	DBGLOG(RTT, INFO, "RTT Cancel status=%d, seq=%d",
				status, rttInfo->ucSeqNum);

	return status;
}

uint32_t rttHandleRttRequest(struct ADAPTER *prAdapter,
			 struct PARAM_RTT_REQUEST *prRequest,
			 uint8_t ucBssIndex)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);
	uint32_t status;

	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return WLAN_STATUS_FAILURE;
	}
	if (!prRequest) {
		DBGLOG(RTT, ERROR, "prRequest is NULL\n");
		return WLAN_STATUS_FAILURE;
	}

	rttInfo = &(prAdapter->rWifiVar.rRttInfo);

	if ((prRequest->ucConfigNum > CFG_RTT_MAX_CANDIDATES) ||
	    (prRequest->fgEnable && prRequest->ucConfigNum == 0) ||
	    (prRequest->fgEnable && rttInfo->fgIsRunning) ||
	    (!prRequest->fgEnable && !rttInfo->fgIsRunning)) {
		DBGLOG(RTT, ERROR,
		       "RTT Request Enable:%d, configNum:%d, Status Running:%d\n",
		       prRequest->fgEnable, prRequest->ucConfigNum,
		       rttInfo->fgIsRunning);
		return WLAN_STATUS_NOT_ACCEPTED;
	}

	if (prRequest->fgEnable)
		/* Start RTT */
		status = rttStartRttRequest(prAdapter, prRequest, ucBssIndex);
	else
		/* Stop RTT */
		status = rttCancelRttRequest(prAdapter, prRequest);
	return status;
}

/* Handle RTT Event */
void rttEventGetCapabilities(struct ADAPTER *prAdapter,
	struct CMD_INFO *prCmdInfo, uint8_t *pucEventBuf)
{
	uint32_t u4QueryInfoLen = 0;
	struct EVENT_LOC_RESP *prLocResp = NULL;
	struct LOC_EVENT_CAPABILITIES *prLocCapa = NULL;
	struct RTT_CAPABILITIES *prCapaBuf =
		(struct RTT_CAPABILITIES *)prCmdInfo->pvInformationBuffer;

	prLocResp = (struct EVENT_LOC_RESP *)pucEventBuf;
	if (!prLocResp) {
		DBGLOG(RTT, ERROR, "prLocResp error!\n");
		return;
	}
	if (prLocResp->ucSubEventId != EVENT_LOC_CAPA) {
		DBGLOG(RTT, ERROR, "RTT EVENT_LOC_CAPA ERROR\n");
		return;
	}

	DBGLOG(RTT, INFO, "Handle RTT EVENT_LOC_CAPA Event\n");

	prLocCapa = (struct LOC_EVENT_CAPABILITIES *) prLocResp->aucBody;

	if (prCmdInfo->fgIsOid) {
		u4QueryInfoLen = sizeof(struct RTT_CAPABILITIES);
		if (prCmdInfo->u2InfoBufLen >= u4QueryInfoLen) {
			prCapaBuf->fgRttOneSidedSupported =
			  prLocCapa->u2LocInitSupported & BIT(0) ? TRUE : FALSE;
			prCapaBuf->fgRttFtmSupported =
			  prLocCapa->u2LocInitSupported & BIT(1) ? TRUE : FALSE;
			prCapaBuf->fgLciSupported = prLocCapa->ucLciSupport;
			prCapaBuf->fgLcrSupported = prLocCapa->ucLcrSupport;
			prCapaBuf->ucPreambleSupport =
			  (uint8_t)(prLocCapa->u2PreambleSupport);
			prCapaBuf->ucBwSupport =
			  (uint8_t)(prLocCapa->u2BwSupport);
			prCapaBuf->fgResponderSupported =
			  prLocCapa->u2LocResSupported & BIT(1) ? TRUE : FALSE;
			prCapaBuf->fgMcVersion = 80;

			DBGLOG(RTT, INFO,
				"FW LOC LocInitSupported=%hhu, LocResSupported=%hhu, lci=%hhu, lcr=%hhu, preamble=%hhu, bw=%hhu, AZbw=%hhu, minDeltatimePerPacket=%llu",
				prLocCapa->u2LocInitSupported,
				prLocCapa->u2LocResSupported,
				prLocCapa->ucLciSupport,
				prLocCapa->ucLcrSupport,
				prLocCapa->u2PreambleSupport,
				prLocCapa->u2BwSupport,
				prLocCapa->u2AzBwSupport,
				prLocCapa->u4MinDeltaTimePerPacket);
		} else {
			DBGLOG(RTT, ERROR,
				"invalid CMD buffer, length=%d",
				prCmdInfo->u2InfoBufLen);
		}

		kalOidComplete(prAdapter->prGlueInfo, prCmdInfo->fgSetQuery,
			       prCmdInfo->u2InfoBufLen, WLAN_STATUS_SUCCESS);
	}
}

void rttEventResult(struct ADAPTER *prAdapter,
	struct EVENT_RTT_RESULT *prEvent)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);
	struct RTT_RESULT_ENTRY *entry;
	uint32_t sz;

	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return;
	}
	if (!rttInfo->fgIsRunning) {
		DBGLOG(RTT, WARN, "RTT is not running\n");
		return;
	} else if (!prEvent) {
		DBGLOG(RTT, ERROR, "RTT null result\n");
		return;
	}

	sz = sizeof(struct RTT_RESULT_ENTRY) + prEvent->u2IELen;

	DBGLOG(RTT, INFO,
		"RTT result MAC=" MACSTR ", status=%d, range=%d (mm)\n",
		MAC2STR(prEvent->rResult.aucMacAddr),
		prEvent->rResult.eStatus,
		prEvent->rResult.i4DistanceMM);

	/* Add result into Result list */
	entry = kalMemAlloc(sz, VIR_MEM_TYPE);
	if (entry) {
		kalMemCopy(&entry->rResult, &prEvent->rResult,
			sizeof(struct RTT_RESULT));
		entry->u2IELen = prEvent->u2IELen;
		kalMemCopy(entry->aucIE, prEvent->aucIE, prEvent->u2IELen);
		LINK_INSERT_TAIL(&rttInfo->rResultList,
			&entry->rLinkEntry);
	}
}

void rttEventDone(struct ADAPTER *prAdapter,
	struct EVENT_RTT_DONE *prEvent)
{
	struct RTT_INFO *rttInfo = rttGetInfo(prAdapter);

	if (!rttInfo) {
		DBGLOG(RTT, ERROR, "rttInfo is NULL\n");
		return;
	}

	if (prEvent == NULL) { /* timeout case */
		DBGLOG(RTT, WARN, "rttRequestDoneTimeOut Seq=%u\n",
			rttInfo->ucSeqNum);
		rttCancelRttRequest(prAdapter, NULL);
	} else { /* Normal rtt done */
		DBGLOG(RTT, INFO,
			"Event RTT done seq: FW %u, Driver %u\n",
			prEvent->ucSeqNum, rttInfo->ucSeqNum);
		if (prEvent->ucSeqNum != rttInfo->ucSeqNum) {
			DBGLOG(RTT, WARN,
			"RTT Event FW/Driver Seq mismatch\n");
			return;
		}
	}

	switch (rttInfo->eRttPeerType) {
	case RTT_PEER_AP:
		kalProcessRttReportDone(prAdapter);
		rttInfo->ucState = RTT_STATE_DONE;
		break;
	case RTT_PEER_STA:
	default:
		/* Do nothing */
		break;
	}
	rttUpdateStatus(prAdapter, rttInfo->ucBssIndex, NULL);
}
#endif /* CFG_SUPPORT_RTT */
