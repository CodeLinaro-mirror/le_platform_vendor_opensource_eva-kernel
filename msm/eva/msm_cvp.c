// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2018-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022-2023, Qualcomm Innovation Center, Inc. All rights reserved.
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * Copyright (c) 2024-2025 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/version.h>

#include "msm_cvp.h"
#include "cvp_hfi.h"
#include "cvp_core_hfi.h"
#include "msm_cvp_buf.h"
#include "msm_gpu_eva.h"
#include "cvp_hfi_api.h"
#include <linux/vmalloc.h>
struct cvp_power_level {
	unsigned long core_sum;
	unsigned long op_core_sum;
	unsigned long bw_sum;
#ifdef LSR_SPLIT_VOTING
	unsigned long lsr_llcc_bw_sum;
	unsigned long lsr_ddr_bw_sum;
#endif
};

int msm_cvp_get_session_info(struct msm_cvp_inst *inst, u32 *session)
{
	int rc = 0;
	struct msm_cvp_inst *s;
	struct msm_cvp_core *core = NULL;
	if (!inst || !session) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return -EINVAL;
	}

	core = list_first_entry(&cvp_driver->cores, struct msm_cvp_core, list);
	if (!core) {
		dprintk(CVP_ERR, "%s: core is NULL", __func__);
		return -EINVAL;
	}

	s = cvp_get_inst_validate(core, inst);
	if (!s){
		dprintk(CVP_ERR, "%s: Session is not valid\n",
						__func__);
		return -ECONNRESET;
	}

	*session = inst->sess_id;
	dprintk(CVP_SESS, "%s: id 0x%x\n", __func__, *session);

	cvp_put_inst(s);
	return rc;
}



static bool cvp_msg_pending(struct cvp_session_queue *sq,
				struct cvp_session_msg **msg, u64 *ktid)
{
	struct cvp_session_msg *mptr, *dummy;
	bool result = false;

	mptr = NULL;
	spin_lock(&sq->lock);
	if (sq->state == QUEUE_INIT || sq->state == QUEUE_INVALID) {
		/* The session is being deleted */
		spin_unlock(&sq->lock);
		*msg = NULL;
		return true;
	}
	result = list_empty(&sq->msgs);
	if (!result) {
		if (!ktid) {
			mptr =
			list_first_entry(&sq->msgs, struct cvp_session_msg,
					node);
			list_del_init(&mptr->node);
			sq->msg_count--;
		} else {
			result = true;
			list_for_each_entry_safe(mptr, dummy, &sq->msgs, node) {
				if (*ktid == mptr->pkt.client_data.kdata) {
					list_del_init(&mptr->node);
					sq->msg_count--;
					result = false;
					break;
				}
			}
			if (result)
				mptr = NULL;
		}
	}
	spin_unlock(&sq->lock);
	*msg = mptr;
	return !result;
}

static int cvp_wait_process_message(struct msm_cvp_inst *inst,
				struct cvp_session_queue *sq, u64 *ktid,
				unsigned long timeout,
				struct eva_kmd_hfi_packet *out)
{
	struct cvp_session_msg *msg = NULL;
	struct cvp_hfi_msg_session_hdr *hdr;
	int rc = 0;
	int32_t return_val = -1;

	if( out && (out->pkt_data[1] ==  HFI_MSG_SESSION_EVA_LSR ))
	{
		while(1){
			if((inst->state == MSM_CVP_CLOSE_DONE) || ( inst->state ==  MSM_CVP_CORE_INVALID ) ){
				dprintk(CVP_WARN, "!!!!!!!!!!!!!Session closed due to some external interrupt " );
				break;
			}
			return_val = wait_event_killable_timeout(sq->wq,cvp_msg_pending(sq, &msg, ktid), timeout);
			if((return_val == 0) && (msg == NULL)){
				dprintk(CVP_WARN, "session queue wait timeout for msg = 0x%x \
					but not tearing down", out->pkt_data[1] );
			}
			else {
				if (return_val == -ERESTARTSYS){
					dprintk(CVP_WARN, "coming out of wait for interrupt due to extenral interrupt\n" );
					dprintk(CVP_ERR, "signal = 0x%08x current->comm = %s current->pid = %d \n", current->pending.signal, current->comm, current->pid);
				}
				else{
					dprintk(CVP_INFO, "LSR MSG packet received\n" );
				}
				break;
			}
		}//while
	}

	else if (wait_event_timeout(sq->wq,
		cvp_msg_pending(sq, &msg, ktid), timeout) == 0) {
		dprintk(CVP_WARN, "session queue wait timeout\n");
		if(inst && inst->core && inst->core->device){
			 print_hfi_queue_info(inst->core->device);
		}
		rc = -ETIMEDOUT;
		goto exit;
	}

	if (msg == NULL) {
		dprintk(CVP_WARN, "%s: queue state %d, msg cnt %d\n", __func__,
					sq->state, sq->msg_count);

		if (inst->state >= MSM_CVP_CLOSE_DONE ||
				(sq->state != QUEUE_ACTIVE &&
				sq->state != QUEUE_START)) {
			rc = -ECONNRESET;
			goto exit;
		}

		msm_cvp_comm_kill_session(inst);
		goto exit;
	}

	if (!out) {
		kmem_cache_free(cvp_driver->msg_cache, msg);
		goto exit;
	}

	hdr = (struct cvp_hfi_msg_session_hdr *)&msg->pkt;
	memcpy(out, &msg->pkt, get_msg_size(hdr));
	if (hdr->client_data.kdata >= get_pkt_array_size())
		msm_cvp_unmap_frame(inst, hdr->client_data.kdata);
	kmem_cache_free(cvp_driver->msg_cache, msg);

exit:
	return rc;
}

static int msm_cvp_session_receive_hfi(struct msm_cvp_inst *inst,
			struct eva_kmd_hfi_packet *out_pkt)
{
	unsigned long wait_time;
	struct cvp_session_queue *sq;
	struct msm_cvp_inst *s;
	struct msm_cvp_core *core = NULL;
	int rc = 0;

	if (!inst) {
		dprintk(CVP_ERR, "%s invalid session\n", __func__);
		return -EINVAL;
	}

	core = list_first_entry(&cvp_driver->cores, struct msm_cvp_core, list);
	if (!core) {
		dprintk(CVP_ERR, "%s: core is NULL", __func__);
		return -EINVAL;
	}

	s = cvp_get_inst_validate(core, inst);
	if (!s){
		dprintk(CVP_ERR, "%s: Session is not valid\n",
						__func__);
		return -ECONNRESET;
	}

	wait_time = msecs_to_jiffies(CVP_MAX_WAIT_TIME);
	sq = &inst->session_queue;

	rc = cvp_wait_process_message(inst, sq, NULL, wait_time, out_pkt);

	cvp_put_inst(inst);
	return rc;
}

static int msm_cvp_session_process_hfi(
	struct msm_cvp_inst *inst,
	struct eva_kmd_hfi_packet *in_pkt,
	unsigned int in_offset,
	unsigned int in_buf_num)
{
	int pkt_idx, pkt_type, rc = 0, i = 0;
	struct cvp_hfi_device *hdev;
	unsigned int offset = 0, buf_num = 0, signal;
	struct cvp_session_queue *sq;
	struct msm_cvp_core *core = NULL;
	struct msm_cvp_inst *s = NULL;
	bool is_config_pkt;
	uint32_t *fd_arr = NULL;
	struct cvp_buf_type *buf = NULL;
	struct cvp_hfi_cmd_session_hdr *cmd_hdr;
	enum buf_map_type map_type = MAP_INVALID;

	if (!inst || !in_pkt) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return -EINVAL;
	}

	core = list_first_entry(&cvp_driver->cores, struct msm_cvp_core, list);
	if (!core) {
		dprintk(CVP_ERR, "%s: core is NULL", __func__);
		return -EINVAL;
	}

	s = cvp_get_inst_validate(core, inst);
	if (!s){
		dprintk(CVP_WARN, "%s: Session is not valid\n",
						__func__);
		return -ECONNRESET;
	}

	hdev = inst->core->device;

	pkt_idx = get_pkt_index((struct cvp_hal_session_cmd_pkt *)in_pkt);
	if (pkt_idx < 0) {
		dprintk(CVP_ERR, "%s incorrect packet %d, %x\n", __func__,
				in_pkt->pkt_data[0],
				in_pkt->pkt_data[1]);
		goto exit;
	} else {
		signal = cvp_hfi_defs[pkt_idx].resp;
		is_config_pkt = cvp_hfi_defs[pkt_idx].is_config_pkt;
	}

	if (signal == HAL_NO_RESP) {
		/* Frame packets are not allowed before session starts*/
		sq = &inst->session_queue;
		spin_lock(&sq->lock);
		if ((sq->state != QUEUE_START && !is_config_pkt) ||
			(sq->state >= QUEUE_INVALID)) {
			/*
			 * A init packet is allowed in case of
			 * QUEUE_ACTIVE, QUEUE_START, QUEUE_STOP
			 * A frame packet is only allowed in case of
			 * QUEUE_START
			 */
			spin_unlock(&sq->lock);
			dprintk(CVP_ERR, "%s: invalid queue state %d\n",
				__func__, sq->state);
			rc = -EINVAL;
			goto exit;
		}
		spin_unlock(&sq->lock);
	}

	if (in_offset && in_buf_num) {
		offset = in_offset;
		buf_num = in_buf_num;
	}
	if (!is_buf_param_valid(buf_num, offset)) {
		dprintk(CVP_ERR, "Incorrect buffer num and offset in cmd\n");
		rc = -EINVAL;
		goto exit;
	}
	pkt_type = in_pkt->pkt_data[1];
	map_type = cvp_find_map_type(pkt_type);

	if((pkt_type == HFI_CMD_SESSION_EVA_LSR_FRAME)|| (pkt_type == HFI_CMD_SESSION_EVA_LSR_SET_DISPLAY_BUFFER))
	{
	    rc = msm_cvp_map_frame_lsr(inst, in_pkt, offset, buf_num);
	}
	else
	{
	    cmd_hdr = (struct cvp_hfi_cmd_session_hdr *)in_pkt;
	    /* The kdata will be overriden by transaction ID if the cmd has buf */
	    cmd_hdr->client_data.kdata = pkt_idx;

		if (map_type == MAP_PERSIST) {
			fd_arr = vmalloc(sizeof(uint32_t) * buf_num);
			if (!fd_arr) {
				dprintk(CVP_ERR, "%s: fd array allocation failed\n", __func__);
				rc = -ENOMEM;
				goto exit;
			} else {
				memset((void *)fd_arr, -1, sizeof(uint32_t) * buf_num);
			}
			rc = msm_cvp_map_user_persist(inst, in_pkt, offset, buf_num, fd_arr);
		} else if (map_type == UNMAP_PERSIST) {
			rc = msm_cvp_mark_user_persist(inst, in_pkt, offset, buf_num);
			if (!rc) {
				rc = msm_cvp_unmap_user_persist(inst, in_pkt, offset, buf_num);
			} else {
				dprintk(CVP_WARN, "%s: Clent persist buffer not found.\n",
							__func__);
			}
		} else {
			rc = msm_cvp_map_frame(inst, in_pkt, offset, buf_num);
		}
	}
	if (rc)
		goto exit;

	rc = call_hfi_op(hdev, session_send, (void *)inst->session, in_pkt);
	if (rc) {
		dprintk(CVP_ERR,"%s: Failed in call_hfi_op %d, %x\n",
				__func__, in_pkt->pkt_data[0],
				in_pkt->pkt_data[1]);
		if (map_type == MAP_FRAME) {
			msm_cvp_unmap_frame(inst, cmd_hdr->client_data.kdata);
		} else if (map_type == MAP_PERSIST) {
			for (i = 0; i < in_buf_num; i++) {
				// Update the in_pkt s.t iova is replaced back with fd
				buf = (struct cvp_buf_type *)&in_pkt->pkt_data[offset];
				offset += sizeof(*buf) >> 2;
				if (!buf->size || fd_arr[i] < 0)
					continue;
				buf->fd = fd_arr[i];
			}
			rc = msm_cvp_mark_user_persist(inst, in_pkt, offset, buf_num);
			if (!rc) {
				rc = msm_cvp_unmap_user_persist(inst, in_pkt, offset, buf_num);
			} else {
				dprintk(CVP_WARN, "%s:  Clent persist buffer not found.\n",
							__func__);
			}
		}
	}
	if (signal != HAL_NO_RESP)
		dprintk(CVP_ERR, "%s signal %d from UMD is not HAL_NO_RESP\n",
			__func__, signal);

exit:
	cvp_put_inst(inst);
	if (map_type == MAP_PERSIST)
		vfree(fd_arr);
	return rc;
}

static bool cvp_fence_wait(struct cvp_fence_queue *q,
			struct cvp_fence_command **fence,
			enum queue_state *state)
{
	struct cvp_fence_command *f;

	*fence = NULL;
	mutex_lock(&q->lock);
	*state = q->state;
	if (*state != QUEUE_START) {
		mutex_unlock(&q->lock);
		return true;
	}

	if (list_empty(&q->wait_list)) {
		mutex_unlock(&q->lock);
		return false;
	}

	f = list_first_entry(&q->wait_list, struct cvp_fence_command, list);
	list_del_init(&f->list);
	list_add_tail(&f->list, &q->sched_list);

	mutex_unlock(&q->lock);
	*fence = f;

	return true;
}

static int cvp_readjust_clock(struct msm_cvp_core *core,
			u32 avg_cycles, enum hfi_hw_thread i)
{
	int rc = 0;
	struct allowed_clock_rates_table *tbl = NULL;
	unsigned int tbl_size = 0;
	unsigned int cvp_min_rate = 0, cvp_max_rate = 0;
	unsigned long tmp = core->curr_freq;
	unsigned long lo_freq = 0;
	u32 j;

	tbl = core->resources.allowed_clks_tbl;
	tbl_size = core->resources.allowed_clks_tbl_size;
	cvp_min_rate = tbl[0].clock_rate;
	cvp_max_rate = tbl[tbl_size - 1].clock_rate;

	if (!((avg_cycles > core->dyn_clk.hi_ctrl_lim[i] &&
			 core->curr_freq != cvp_max_rate) ||
			(avg_cycles <= core->dyn_clk.lo_ctrl_lim[i] &&
			 core->curr_freq != cvp_min_rate))) {
		return rc;
	}

	core->curr_freq = ((avg_cycles * core->dyn_clk.sum_fps[i]) << 1)/3;
	dprintk(CVP_PWR,
		"%s - cycles tot %u, avg %u. sum_fps %u, cur_freq %u\n",
		__func__,
		core->dyn_clk.cycle[i].total,
		avg_cycles,
		core->dyn_clk.sum_fps[i],
		core->curr_freq);

	if (core->curr_freq > cvp_max_rate) {
		core->curr_freq = cvp_max_rate;
		lo_freq = (tbl_size > 1) ?
			tbl[tbl_size - 2].clock_rate :
			cvp_min_rate;
	} else  if (core->curr_freq <= cvp_min_rate) {
		core->curr_freq = cvp_min_rate;
		lo_freq = cvp_min_rate;
	} else {
		for (j = 1; j < tbl_size; j++)
			if (core->curr_freq <= tbl[j].clock_rate)
				break;
		core->curr_freq = tbl[j].clock_rate;
		lo_freq = tbl[j-1].clock_rate;
	}

	if (core->orig_core_sum > core->curr_freq) {
		dprintk(CVP_PWR,
			"%s - %d - Cancel readjust, core %u, freq %u\n",
			__func__, i, core->orig_core_sum, core->curr_freq);
		core->curr_freq = tmp;
		return rc;
	}

	dprintk(CVP_PWR,
			"%s:%d - %d - Readjust to %u\n",
			__func__, __LINE__, i, core->curr_freq);
	rc = msm_cvp_set_clocks(core);
	if (rc) {
		dprintk(CVP_ERR,
			"Failed to set clock rate %u: %d %s\n",
			core->curr_freq, rc, __func__);
		core->curr_freq = tmp;
	} else {
		lo_freq = (lo_freq < core->dyn_clk.conf_freq) ?
			core->dyn_clk.conf_freq : lo_freq;
		core->dyn_clk.hi_ctrl_lim[i] = core->dyn_clk.sum_fps[i] ?
			((core->curr_freq*3)>>1)/core->dyn_clk.sum_fps[i] : 0;
		core->dyn_clk.lo_ctrl_lim[i] =
			core->dyn_clk.sum_fps[i] ?
			((lo_freq*3)>>1)/core->dyn_clk.sum_fps[i] : 0;

		dprintk(CVP_PWR,
			"%s - Readjust clk to %u. New lim [%d] hi %u lo %u\n",
			__func__, core->curr_freq, i,
			core->dyn_clk.hi_ctrl_lim[i],
			core->dyn_clk.lo_ctrl_lim[i]);
	}

	return rc;
}
void *get_sessObj_from_idr(struct msm_cvp_inst *inst)
{
	void *sessObj = NULL;
	struct msm_cvp_core *core = NULL;

	if (!inst || !inst->core) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return NULL;
	}

	core = inst->core;
	mutex_lock(&core->idr_mtx);
	sessObj = idr_find(&core->sess_idr, inst->sess_id);
	mutex_unlock(&core->idr_mtx);
	if (!sessObj)
		dprintk(CVP_ERR, "%s: Could not find the sess obj for given idr id\n",
				__func__);

	return sessObj;
}

u32 get_sessId_from_idr(void *session)
{
	void *ptr = NULL;
	u32 sess_id = 0;
	struct msm_cvp_core *core = NULL;

	core = list_first_entry(&cvp_driver->cores, struct msm_cvp_core, list);
	if(!session || !core)
		return -EINVAL;
	mutex_lock(&core->idr_mtx);
	idr_for_each_entry(&core->sess_idr, ptr, sess_id) {
		if (ptr == session) {
			mutex_unlock(&core->idr_mtx);
			return sess_id;
		}
	}
	mutex_unlock(&core->idr_mtx);
	return -1;
}

static int cvp_check_clock(struct msm_cvp_inst *inst,
			struct cvp_hfi_msg_session_hdr_ext *hdr)
{
	int rc = 0;
	u32 i, j;
	u32 hw_cycles[HFI_MAX_HW_THREADS] = {0};
	u32 fw_cycles = 0;
	struct msm_cvp_core *core = inst->core;

	for (i = 0; i < HFI_MAX_HW_ACTIVATIONS_PER_FRAME; ++i)
		fw_cycles += hdr->fw_cycles[i];

	for (i = 0; i < HFI_MAX_HW_THREADS; ++i)
		for (j = 0; j < HFI_MAX_HW_ACTIVATIONS_PER_FRAME; ++j)
			hw_cycles[i] += hdr->hw_cycles[i][j];

	dprintk(CVP_PWR, "%s - cycles fw %u. FDU %d MPU %d ODU %d ICA %d\n",
		__func__, fw_cycles, hw_cycles[0],
		hw_cycles[1], hw_cycles[2], hw_cycles[3]);

	mutex_lock(&core->clk_lock);
	for (i = 0; i < HFI_MAX_HW_THREADS; ++i) {
		dprintk(CVP_PWR, "%s - %d: hw_cycles %u, tens_thresh %u\n",
			__func__, i, hw_cycles[i],
			core->dyn_clk.hi_ctrl_lim[i]);
		if (core->dyn_clk.hi_ctrl_lim[i]) {
			if (core->dyn_clk.cycle[i].size < CVP_CYCLE_STAT_SIZE)
				core->dyn_clk.cycle[i].size++;
			else
				core->dyn_clk.cycle[i].total -=
					core->dyn_clk.cycle[i].busy[
					core->dyn_clk.cycle[i].idx];
			if (hw_cycles[i]) {
				core->dyn_clk.cycle[i].busy[
					core->dyn_clk.cycle[i].idx]
					= hw_cycles[i] + fw_cycles;
				core->dyn_clk.cycle[i].total
					+= hw_cycles[i] + fw_cycles;
				dprintk(CVP_PWR,
					"%s: busy (hw + fw) cycles = %u\n",
					__func__,
					core->dyn_clk.cycle[i].busy[
						core->dyn_clk.cycle[i].idx]);
				dprintk(CVP_PWR, "total cycles %u\n",
					core->dyn_clk.cycle[i].total);
			} else {
				core->dyn_clk.cycle[i].busy[
					core->dyn_clk.cycle[i].idx] =
					hdr->busy_cycles;
				core->dyn_clk.cycle[i].total +=
					hdr->busy_cycles;
				dprintk(CVP_PWR,
					"%s - busy cycles = %u total %u\n",
					__func__,
					core->dyn_clk.cycle[i].busy[
						core->dyn_clk.cycle[i].idx],
					core->dyn_clk.cycle[i].total);
			}

			core->dyn_clk.cycle[i].idx =
				(core->dyn_clk.cycle[i].idx ==
				  CVP_CYCLE_STAT_SIZE-1) ?
				0 : core->dyn_clk.cycle[i].idx+1;

			dprintk(CVP_PWR, "%s - %d: size %u, tens_thresh %u\n",
				__func__, i, core->dyn_clk.cycle[i].size,
				core->dyn_clk.hi_ctrl_lim[i]);
			if (core->dyn_clk.cycle[i].size == CVP_CYCLE_STAT_SIZE
				&& core->dyn_clk.hi_ctrl_lim[i] != 0) {
				u32 avg_cycles =
					core->dyn_clk.cycle[i].total>>3;

				rc = cvp_readjust_clock(core,
							avg_cycles,
							i);
			}
		}
	}
	mutex_unlock(&core->clk_lock);

	return rc;
}

static int cvp_fence_proc(struct msm_cvp_inst *inst,
			struct cvp_fence_command *fc,
			struct cvp_hfi_cmd_session_hdr *pkt)
{
	int rc = 0;
	unsigned long timeout;
	u64 ktid;
	int synx_state = SYNX_STATE_SIGNALED_SUCCESS;
	struct cvp_hfi_device *hdev;
	struct cvp_session_queue *sq;
	u32 hfi_err = HFI_ERR_NONE;
	struct cvp_hfi_msg_session_hdr_ext hdr;
	bool clock_check = false;

	dprintk(CVP_SYNX, "%s %s\n", current->comm, __func__);

	hdev = inst->core->device;
	sq = &inst->session_queue_fence;
	ktid = pkt->client_data.kdata;

	rc = cvp_synx_ops(inst, CVP_INPUT_SYNX, fc, &synx_state);
	if (rc) {
		msm_cvp_unmap_frame(inst, pkt->client_data.kdata);
		goto exit;
	}

	rc = call_hfi_op(hdev, session_send, (void *)inst->session,
			(struct eva_kmd_hfi_packet *)pkt);
	if (rc) {
		dprintk(CVP_ERR, "%s %s: Failed in call_hfi_op %d, %x\n",
			current->comm, __func__, pkt->size, pkt->packet_type);
		#if IS_REACHABLE(CONFIG_MSM_GLOBAL_SYNX)
		synx_state = SYNX_STATE_SIGNALED_ERROR;
		#elif IS_REACHABLE(CONFIG_MSM_GLOBAL_SYNX_V2)
		synx_state = SYNX_STATE_SIGNALED_CANCEL;
		#endif
		goto exit;
	}

	timeout = msecs_to_jiffies(CVP_MAX_WAIT_TIME);
	rc = cvp_wait_process_message(inst, sq, &ktid, timeout,
				(struct eva_kmd_hfi_packet *)&hdr);

	/* Only FD support dcvs at certain FW */
	if (!msm_cvp_dcvs_disable &&
		hdr.packet_type == HFI_MSG_SESSION_CVP_FD) {
		if (hdr.size == sizeof(struct cvp_hfi_msg_session_hdr_ext)
			+ sizeof(struct cvp_hfi_buf_type)) {
			struct cvp_hfi_msg_session_hdr_ext *fhdr =
				(struct cvp_hfi_msg_session_hdr_ext *)&hdr;
			struct msm_cvp_core *core = inst->core;

			dprintk(CVP_PWR, "busy cycle %d, total %d\n",
				fhdr->busy_cycles, fhdr->total_cycles);

			if (core && (core->dyn_clk.sum_fps[HFI_HW_FDU] ||
				core->dyn_clk.sum_fps[HFI_HW_MPU] ||
				core->dyn_clk.sum_fps[HFI_HW_OD] ||
				core->dyn_clk.sum_fps[HFI_HW_ICA])) {
				clock_check = true;
			}
		} else {
			dprintk(CVP_WARN, "dcvs is disabled, %d != %d + %d\n",
				hdr.size, sizeof(struct cvp_hfi_msg_session_hdr_ext),
				sizeof(struct cvp_hfi_buf_type));
		}
	}
	hfi_err = hdr.error_type;
	if (rc) {
		dprintk(CVP_ERR, "%s %s: cvp_wait_process_message rc %d\n",
			current->comm, __func__, rc);
		#if IS_REACHABLE(CONFIG_MSM_GLOBAL_SYNX)
		synx_state = SYNX_STATE_SIGNALED_ERROR;
		#elif IS_REACHABLE(CONFIG_MSM_GLOBAL_SYNX_V2)
		synx_state = SYNX_STATE_SIGNALED_CANCEL;
		#endif
		goto exit;
	}
	if (hfi_err == HFI_ERR_SESSION_FLUSHED) {
		dprintk(CVP_SYNX, "%s %s: cvp_wait_process_message flushed\n",
			current->comm, __func__);
		synx_state = SYNX_STATE_SIGNALED_CANCEL;
	} else if (hfi_err == HFI_ERR_SESSION_STREAM_CORRUPT) {
		dprintk(CVP_INFO, "%s %s: cvp_wait_process_msg non-fatal %d\n",
		current->comm, __func__, hfi_err);
		synx_state = SYNX_STATE_SIGNALED_SUCCESS;
	} else if (hfi_err != HFI_ERR_NONE) {
		dprintk(CVP_ERR, "%s %s: cvp_wait_process_message hfi err %d\n",
			current->comm, __func__, hfi_err);
		synx_state = SYNX_STATE_SIGNALED_CANCEL;
	}

exit:
	rc = cvp_synx_ops(inst, CVP_OUTPUT_SYNX, fc, &synx_state);
	if (clock_check)
		cvp_check_clock(inst,
			(struct cvp_hfi_msg_session_hdr_ext *)&hdr);
	return rc;
}

static int cvp_alloc_fence_data(struct cvp_fence_command **f, u32 size)
{
	struct cvp_fence_command *fcmd;
	int alloc_size = sizeof(struct cvp_hfi_msg_session_hdr_ext);

	fcmd = kzalloc(sizeof(struct cvp_fence_command), GFP_KERNEL);
	if (!fcmd)
		return -ENOMEM;

	alloc_size = (alloc_size >= size) ? alloc_size : size;
	fcmd->pkt = kzalloc(alloc_size, GFP_KERNEL);
	if (!fcmd->pkt) {
		kfree(fcmd);
		return -ENOMEM;
	}

	*f = fcmd;
	return 0;
}

static void cvp_free_fence_data(struct cvp_fence_command *f)
{
	kfree(f->pkt);
	f->pkt = NULL;
	kfree(f);
	f = NULL;
}

static int cvp_fence_thread(void *data)
{
	int rc = 0;
	struct msm_cvp_inst *inst;
	struct cvp_fence_queue *q;
	enum queue_state state;
	struct cvp_fence_command *f;
	struct cvp_hfi_cmd_session_hdr *pkt;
	u32 *synx;
	u64 ktid;

	dprintk(CVP_SYNX, "Enter %s\n", current->comm);

	inst = (struct msm_cvp_inst *)data;
	if (!inst || !inst->core || !inst->core->device) {
		dprintk(CVP_ERR, "%s invalid inst %pK\n", current->comm, inst);
		rc = -EINVAL;
		goto exit;
	}

	q = &inst->fence_cmd_queue;

wait:
	dprintk(CVP_SYNX, "%s starts wait\n", current->comm);

	f = NULL;
	wait_event_interruptible(q->wq, cvp_fence_wait(q, &f, &state));
	if (state != QUEUE_START)
		goto exit;

	if (!f)
		goto wait;

	pkt = f->pkt;
	synx = (u32 *)f->synx;

	ktid = pkt->client_data.kdata & (FENCE_BIT - 1);
	dprintk(CVP_SYNX, "%s pkt type %d on ktid %llu frameID %llu\n",
		current->comm, pkt->packet_type, ktid, f->frame_id);

	rc = cvp_fence_proc(inst, f, pkt);

	mutex_lock(&q->lock);
	cvp_release_synx(inst, f);
	list_del_init(&f->list);
	state = q->state;
	mutex_unlock(&q->lock);

	dprintk(CVP_SYNX, "%s done with %d ktid %llu frameID %llu rc %d\n",
		current->comm, pkt->packet_type, ktid, f->frame_id, rc);

	cvp_free_fence_data(f);

	if (rc && state != QUEUE_START)
		goto exit;

	goto wait;

exit:
	dprintk(CVP_SYNX, "%s exit\n", current->comm);
	cvp_put_inst(inst);
#if (LINUX_VERSION_CODE < KERNEL_VERSION(5, 17, 0))
	do_exit(rc);
#else
	kthread_complete_and_exit(NULL, rc);
#endif

	return rc;
}

static int msm_cvp_session_process_hfi_fence(struct msm_cvp_inst *inst,
					struct eva_kmd_arg *arg)
{
	int rc = 0;
	int idx;
	struct eva_kmd_hfi_fence_packet *fence_pkt;
	struct eva_kmd_hfi_synx_packet *synx_pkt;
	struct eva_kmd_fence_ctrl *kfc;
	struct cvp_hfi_cmd_session_hdr *pkt;
	unsigned int offset = 0, buf_num = 0, in_offset, in_buf_num;
	struct msm_cvp_inst *s;
	struct cvp_fence_command *f;
	struct cvp_fence_queue *q;
	u32 *fence;
	enum op_mode mode;

	if (!inst || !inst->core || !arg || !inst->core->device) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return -EINVAL;
	}

	s = cvp_get_inst_validate(inst->core, inst);
	if (!s)
		return -ECONNRESET;

	q = &inst->fence_cmd_queue;

	mutex_lock(&q->lock);
	mode = q->mode;
	mutex_unlock(&q->lock);

	if (mode == OP_DRAINING) {
		dprintk(CVP_SYNX, "%s: flush in progress\n", __func__);
		rc = -EBUSY;
		goto exit;
	}

	in_offset = arg->buf_offset;
	in_buf_num = arg->buf_num;

	fence_pkt = &arg->data.hfi_fence_pkt;
	pkt = (struct cvp_hfi_cmd_session_hdr *)&fence_pkt->pkt_data;
	idx = get_pkt_index((struct cvp_hal_session_cmd_pkt *)pkt);

	if (idx < 0 ||
		(pkt->size > MAX_HFI_FENCE_OFFSET * sizeof(unsigned int))) {
		dprintk(CVP_ERR, "%s incorrect packet %d %#x\n", __func__,
				pkt->size, pkt->packet_type);
		rc = -EINVAL;
		goto exit;
	}

	if (in_offset && in_buf_num) {
		offset = in_offset;
		buf_num = in_buf_num;
	}

	if (!is_buf_param_valid(buf_num, offset)) {
		dprintk(CVP_ERR, "Incorrect buf num and offset in cmd\n");
		rc = -EINVAL;
		goto exit;
	}
	rc = msm_cvp_map_frame(inst, (struct eva_kmd_hfi_packet *)pkt, offset,
				buf_num);
	if (rc)
		goto exit;

	rc = cvp_alloc_fence_data(&f, pkt->size);
	if (rc){
		msm_cvp_unmap_frame(inst, pkt->client_data.kdata);
		goto exit;
	}

	f->type = cvp_hfi_defs[idx].type;
	f->mode = OP_NORMAL;

	synx_pkt = &arg->data.hfi_synx_pkt;
	if (synx_pkt->fence_data[0] != 0xFEEDFACE) {
		dprintk(CVP_ERR, "%s deprecated synx path\n", __func__);
		cvp_free_fence_data(f);
		msm_cvp_unmap_frame(inst, pkt->client_data.kdata);
		rc = -EINVAL;
		goto exit;
	} else {
		kfc = &synx_pkt->fc;
		fence = (u32 *)&kfc->fences;
		f->frame_id = kfc->frame_id;
		f->signature = 0xFEEDFACE;
		f->num_fences = kfc->num_fences;
		f->output_index = kfc->output_index;
	}

	if (f->num_fences > (MAX_HFI_FENCE_SIZE / 2)) {
		dprintk(CVP_ERR, "%s: Max number of fences exceeded!  Max number supported: %d, num_fences: %d",
				__func__,(MAX_HFI_FENCE_SIZE / 2), f->num_fences);
		cvp_free_fence_data(f);
		msm_cvp_unmap_frame(inst, pkt->client_data.kdata);
		rc = -EINVAL;
		goto exit;
	}
	dprintk(CVP_SYNX, "%s: frameID %llu ktid %llu\n",
			__func__, f->frame_id, pkt->client_data.kdata);

	memcpy(f->pkt, pkt, pkt->size);

	f->pkt->client_data.kdata |= FENCE_BIT;

	rc = cvp_import_synx(inst, f, fence);
	if (rc) {
		cvp_free_fence_data(f);
		goto exit;
	}

	mutex_lock(&q->lock);
	list_add_tail(&f->list, &inst->fence_cmd_queue.wait_list);
	mutex_unlock(&q->lock);

	wake_up(&inst->fence_cmd_queue.wq);

exit:
	cvp_put_inst(s);
	return rc;
}

static inline int div_by_1dot5(unsigned int a)
{
	unsigned long i = a << 1;

	return (unsigned int) i/3;
}

static inline int max_3(unsigned int a, unsigned int b, unsigned int c)
{
	return (a >= b) ? ((a >= c) ? a : c) : ((b >= c) ? b : c);
}

static bool is_subblock_profile_existed(struct msm_cvp_inst *inst)
{
	return (inst->prop.od_cycles ||
			inst->prop.mpu_cycles ||
			inst->prop.fdu_cycles ||
			inst->prop.xra_cycles ||
#ifdef LSR_SPLIT_VOTING
			inst->prop.lsr_cycles ||
#endif
			inst->prop.ica_cycles  );
}
static void aggregate_lsr_clk_update(struct msm_cvp_core *core,
		struct cvp_power_level *nrt_pwr,
	struct cvp_power_level *rt_pwr,
	unsigned int max_clk_rate)
{
	struct msm_cvp_inst *inst = NULL;
	int i = 0;
	unsigned long lsr_sum[2] = {0};
	unsigned long op_lsr_max[2] = {0};
        uint8_t lsr_session_counter = 0;
        if(core) {
		core->dyn_clk.sum_fps[HFI_HW_LSR] = 0;
		list_for_each_entry(inst, &core->instances, list) {

			if (inst != NULL && inst->prop.type == HFI_SESSION_LSR){

				lsr_session_counter++;
				if (inst->state == MSM_CVP_CORE_INVALID ||
					inst->state == MSM_CVP_CORE_UNINIT ||
					!is_subblock_profile_existed(inst))
					continue;
				if (inst->prop.priority <= CVP_RT_PRIO_THRESHOLD) {
					/* Non-realtime session use index 0 */
					i = 0;
				} else {
					i = 1;
				}
				dprintk(CVP_PROF, "pwrUpdate lsr = %u\n",inst->prop.lsr_cycles);
				dprintk(CVP_PROF, "pwrUpdate  lsr_o = %u\n",inst->prop.lsr_op_cycles);
				lsr_sum[i] += inst->prop.lsr_cycles;
				op_lsr_max[i] = (op_lsr_max[i] >= inst->prop.lsr_op_cycles) ?
				op_lsr_max[i] : inst->prop.lsr_op_cycles;

				core->dyn_clk.sum_fps[HFI_HW_LSR] += inst->prop.fps[HFI_HW_LSR];
				dprintk(CVP_PROF, " i = %d lsr_sum[i] = %d, op_lsr_max[i] = %d \n",
					i, lsr_sum[i], op_lsr_max[i] );
			}
		}

		if( lsr_session_counter ){
			nrt_pwr->core_sum += lsr_sum[0];
			nrt_pwr->op_core_sum = op_lsr_max[0];

			rt_pwr->core_sum += lsr_sum[1];
			rt_pwr->op_core_sum = op_lsr_max[1];
			dprintk(CVP_PROF, " nrt_pwr->core_sum   = %d, rt_pwr->core_sum = %d \n",
				nrt_pwr->core_sum, rt_pwr->core_sum  );
			dprintk(CVP_PROF, "nrt_pwr->op_core_sum  = %d, rt_pwr->op_core_sum = %d \n",
				nrt_pwr->op_core_sum, rt_pwr->op_core_sum );

		}
	}
}



static void aggregate_power_update(struct msm_cvp_core *core,
	struct cvp_power_level *nrt_pwr,
	struct cvp_power_level *rt_pwr,
	unsigned int max_clk_rate)
{
	struct msm_cvp_inst *inst;
	int i;
	unsigned long fdu_sum[2] = {0}, od_sum[2] = {0}, mpu_sum[2] = {0};
	unsigned long ica_sum[2] = {0}, fw_sum[2] = {0},xra_sum[2] = {0};
	unsigned long op_fdu_max[2] = {0}, op_od_max[2] = {0};
	unsigned long op_mpu_max[2] = {0}, op_ica_max[2] = {0},op_xra_max[2] = {0};
	unsigned long op_fw_max[2] = {0}, bw_sum[2] = {0}, op_bw_max[2] = {0};
#ifdef LSR_SPLIT_VOTING

	unsigned long lsr_llcc_bw_sum[2] = {0}, lsr_llcc_op_bw_max[2] = {0};
	unsigned long lsr_ddr_bw_sum[2] = {0}, lsr_ddr_op_bw_max[2] = {0};
#endif
	core->dyn_clk.sum_fps[HFI_HW_FDU] = 0;
	core->dyn_clk.sum_fps[HFI_HW_MPU] = 0;
	core->dyn_clk.sum_fps[HFI_HW_OD]  = 0;
	core->dyn_clk.sum_fps[HFI_HW_ICA] = 0;
	core->dyn_clk.sum_fps[HFI_HW_XRA] = 0;


	list_for_each_entry(inst, &core->instances, list) {
		if (inst->state == MSM_CVP_CORE_INVALID ||
			inst->state == MSM_CVP_CORE_UNINIT ||
			!is_subblock_profile_existed(inst))
			continue;
		if (inst->prop.priority <= CVP_RT_PRIO_THRESHOLD) {
			/* Non-realtime session use index 0 */
			i = 0;
		} else {
			i = 1;
		}
		dprintk(CVP_PROF, "pwrUpdate fdu %u od %u mpu %u ica %u xra %u\n",
			inst->prop.fdu_cycles,
			inst->prop.od_cycles,
			inst->prop.mpu_cycles,
			inst->prop.ica_cycles,
			inst->prop.xra_cycles);
		dprintk(CVP_PROF, "pwrUpdate fw %u fdu_o %u od_o %u mpu_o %u xra_o %u\n",
			inst->prop.fw_cycles,
			inst->prop.fdu_op_cycles,
			inst->prop.od_op_cycles,
			inst->prop.mpu_op_cycles,
			inst->prop.xra_op_cycles);
		dprintk(CVP_PROF, "pwrUpdate ica_o %u fw_o %u bw %u bw_o %u\n",
			inst->prop.ica_op_cycles,
			inst->prop.fw_op_cycles,
			inst->prop.ddr_bw,
			inst->prop.ddr_op_bw);
#ifdef LSR_SPLIT_VOTING

		dprintk(CVP_PROF, "pwrUpdate ica_o %u fw_o %u bw %u bw_o %u lsr_llcc_bw = %u \
			               lsr_llcc_op_bw = %u lsr_ddr_bw = %u lsr_ddr_op_bw = %u \n",
			inst->prop.ica_op_cycles,
			inst->prop.fw_op_cycles,
			inst->prop.ddr_bw,
			inst->prop.ddr_op_bw,
			inst->prop.nBwLsr_LLCC,
			inst->prop.nOpBwLsr_LLCC,
			inst->prop.nBwLsr_Ddr,
			inst->prop.nOpBwLsr_Ddr);

#endif
		fdu_sum[i] += inst->prop.fdu_cycles;
		od_sum[i] += inst->prop.od_cycles;
		mpu_sum[i] += inst->prop.mpu_cycles;
		ica_sum[i] += inst->prop.ica_cycles;
		fw_sum[i] += inst->prop.fw_cycles;
		xra_sum[i] += inst->prop.xra_cycles;
		op_fdu_max[i] =
			(op_fdu_max[i] >= inst->prop.fdu_op_cycles) ?
			op_fdu_max[i] : inst->prop.fdu_op_cycles;
		op_od_max[i] =
			(op_od_max[i] >= inst->prop.od_op_cycles) ?
			op_od_max[i] : inst->prop.od_op_cycles;
		op_mpu_max[i] =
			(op_mpu_max[i] >= inst->prop.mpu_op_cycles) ?
			op_mpu_max[i] : inst->prop.mpu_op_cycles;
		op_ica_max[i] =
			(op_ica_max[i] >= inst->prop.ica_op_cycles) ?
			op_ica_max[i] : inst->prop.ica_op_cycles;
		op_fw_max[i] =
			(op_fw_max[i] >= inst->prop.fw_op_cycles) ?
			op_fw_max[i] : inst->prop.fw_op_cycles;
		op_xra_max[i] =
			(op_xra_max[i] >= inst->prop.xra_op_cycles) ?
			op_xra_max[i] : inst->prop.xra_op_cycles;
		bw_sum[i] += inst->prop.ddr_bw;
		op_bw_max[i] =
			(op_bw_max[i] >= inst->prop.ddr_op_bw) ?
			op_bw_max[i] : inst->prop.ddr_op_bw;
#ifdef LSR_SPLIT_VOTING
		lsr_llcc_bw_sum[i] += inst->prop.nBwLsr_LLCC;
		lsr_ddr_bw_sum[i] += inst->prop.nBwLsr_Ddr;
		lsr_llcc_op_bw_max[i] =
			(lsr_llcc_op_bw_max[i] >= inst->prop.nOpBwLsr_LLCC) ?
			lsr_llcc_op_bw_max[i] : inst->prop.nOpBwLsr_LLCC;
		lsr_ddr_op_bw_max[i] =
			(lsr_ddr_op_bw_max[i] >= inst->prop.nOpBwLsr_Ddr) ?
			lsr_ddr_op_bw_max[i] : inst->prop.nOpBwLsr_Ddr;

		dprintk(CVP_PROF, " i = %d lsr_llcc_bw_sum[i] = %d, lsr_ddr_bw_sum[i] = %d \n",
			i, lsr_llcc_bw_sum[i], lsr_ddr_bw_sum[i] );
		dprintk(CVP_PROF, " i = %d lsr_llcc_op_bw_max[i] = %d, lsr_ddr_op_bw_max[i] = %d \n",
			i, lsr_llcc_op_bw_max[i], lsr_ddr_op_bw_max[i] );
#endif
		dprintk(CVP_PWR, "%s:%d - fps fdu %d mpu %d od %d ica %d\n",
			__func__, __LINE__,
			inst->prop.fps[HFI_HW_FDU], inst->prop.fps[HFI_HW_MPU],
			inst->prop.fps[HFI_HW_OD], inst->prop.fps[HFI_HW_ICA]);

#ifdef LSR_SPLIT_VOTING
		dprintk(CVP_PWR, "%s:%d - fps fdu %d mpu %d od %d ica %d lsr =%d\n",
			__func__, __LINE__,
			inst->prop.fps[HFI_HW_FDU], inst->prop.fps[HFI_HW_MPU],
			inst->prop.fps[HFI_HW_OD], inst->prop.fps[HFI_HW_ICA],
			inst->prop.fps[HFI_HW_LSR]);
#endif
		core->dyn_clk.sum_fps[HFI_HW_FDU] += inst->prop.fps[HFI_HW_FDU];
		core->dyn_clk.sum_fps[HFI_HW_MPU] += inst->prop.fps[HFI_HW_MPU];
		core->dyn_clk.sum_fps[HFI_HW_OD] += inst->prop.fps[HFI_HW_OD];
		core->dyn_clk.sum_fps[HFI_HW_ICA] += inst->prop.fps[HFI_HW_ICA];
		core->dyn_clk.sum_fps[HFI_HW_XRA] += inst->prop.fps[HFI_HW_XRA];
		dprintk(CVP_PWR, "%s:%d - sum_fps fdu %d mpu %d od %d ica %d xra %d\n",
			__func__, __LINE__,
			core->dyn_clk.sum_fps[HFI_HW_FDU],
			core->dyn_clk.sum_fps[HFI_HW_MPU],
			core->dyn_clk.sum_fps[HFI_HW_OD],
			core->dyn_clk.sum_fps[HFI_HW_ICA],
			core->dyn_clk.sum_fps[HFI_HW_XRA]);
	}

	for (i = 0; i < 2; i++) {
		fdu_sum[i] = max_3(fdu_sum[i], od_sum[i], mpu_sum[i]);
		fdu_sum[i] = max_3(fdu_sum[i], ica_sum[i], fw_sum[i]);
		fdu_sum[i] = max_3(fdu_sum[i], xra_sum[i], fw_sum[i]);

		op_fdu_max[i] = max_3(op_fdu_max[i], op_od_max[i],
			op_mpu_max[i]);
		op_fdu_max[i] = max_3(op_fdu_max[i],
			op_ica_max[i], op_fw_max[i]);
		op_fdu_max[i] = max_3(op_fdu_max[i],
			op_xra_max[i], op_fw_max[i]);
		op_fdu_max[i] =
			(op_fdu_max[i] > max_clk_rate) ?
			max_clk_rate : op_fdu_max[i];
		bw_sum[i] = (bw_sum[i] >= op_bw_max[i]) ?
			bw_sum[i] : op_bw_max[i];
#ifdef LSR_SPLIT_VOTING
		lsr_llcc_bw_sum[i] = (lsr_llcc_bw_sum[i] >= lsr_llcc_op_bw_max[i]) ?
			lsr_llcc_bw_sum[i] : lsr_llcc_op_bw_max[i];
		lsr_ddr_bw_sum[i] = (lsr_ddr_bw_sum[i] >= lsr_ddr_op_bw_max[i]) ?
			lsr_ddr_bw_sum[i] : lsr_ddr_op_bw_max[i];

		dprintk(CVP_PROF, " i = %d lsr_llcc_bw_sum[i] = %d, lsr_ddr_bw_sum[i] = %d \n",
			i, lsr_llcc_bw_sum[i], lsr_ddr_bw_sum[i] );

#endif

	}

		nrt_pwr->core_sum += fdu_sum[0];
		nrt_pwr->op_core_sum = (nrt_pwr->op_core_sum >= op_fdu_max[0]) ?
			nrt_pwr->op_core_sum : op_fdu_max[0];
		nrt_pwr->bw_sum += bw_sum[0];
#ifdef LSR_SPLIT_VOTING

		nrt_pwr->lsr_llcc_bw_sum += lsr_llcc_bw_sum[0];
		nrt_pwr->lsr_ddr_bw_sum += lsr_ddr_bw_sum[0];
		dprintk(CVP_PROF, "nrt_pwr->lsr_llcc_bw_sum = %d,  nrt_pwr->lsr_ddr_bw_sum = %d ",
			nrt_pwr->lsr_llcc_bw_sum,  nrt_pwr->lsr_ddr_bw_sum );
#endif
		rt_pwr->core_sum += fdu_sum[1];
		rt_pwr->op_core_sum = (rt_pwr->op_core_sum >= op_fdu_max[1]) ?
			rt_pwr->op_core_sum : op_fdu_max[1];
		rt_pwr->bw_sum += bw_sum[1];
#ifdef LSR_SPLIT_VOTING
		rt_pwr->lsr_llcc_bw_sum += lsr_llcc_bw_sum[1];
		rt_pwr->lsr_ddr_bw_sum += lsr_ddr_bw_sum[1];
		dprintk(CVP_PROF, " rt_pwr->lsr_llcc_bw_sum = %d,  rt_pwr->lsr_ddr_bw_sum  = %d ",
			rt_pwr->lsr_llcc_bw_sum,  rt_pwr->lsr_ddr_bw_sum );
		dprintk(CVP_PROF, "nrt_pwr->lsr_llcc_bw_sum = %d,  nrt_pwr->lsr_ddr_bw_sum = %d ",
			nrt_pwr->lsr_llcc_bw_sum,  nrt_pwr->lsr_ddr_bw_sum );
#endif
}

/**
 * adjust_bw_freqs(): calculate CVP clock freq and bw required to sustain
 * required use case.
 * Bandwidth vote will be best-effort, not returning error if the request
 * b/w exceeds max limit.
 * Clock vote from non-realtime sessions will be best effort, not returning
 * error if the aggreated session clock request exceeds max limit.
 * Clock vote from realtime session will be hard request. If aggregated
 * session clock request exceeds max limit, the function will return
 * error.
 *
 * Ensure caller acquires clk_lock!
 */
static int adjust_bw_freqs(void)
{
	struct msm_cvp_core *core;
	struct iris_hfi_device *hdev;
	struct bus_info *bus = NULL;
#ifdef LSR_SPLIT_VOTING
	struct bus_info *lsr_llcc_bus = NULL;
	struct bus_info *lsr_ddr_bus = NULL;
	unsigned int lsr_llcc_max_bw = 0, lsr_llcc_min_bw = 0;
	unsigned int lsr_ddr_max_bw = 0, lsr_ddr_min_bw = 0;
#endif

	struct clock_set *clocks;
	struct clock_info *cl;
	struct allowed_clock_rates_table *tbl = NULL;
	unsigned int tbl_size;
	unsigned int cvp_min_rate, cvp_max_rate, max_bw, min_bw;

	struct cvp_power_level rt_pwr = {0}, nrt_pwr = {0};
	struct cvp_power_level lsr_rt_pwr = {0}, lsr_nrt_pwr = {0};
	unsigned long tmp, core_sum, op_core_sum, bw_sum;
	unsigned long lsr_core_sum = 0, lsr_op_core_sum = 0;

#ifdef LSR_SPLIT_VOTING
	unsigned long lsr_llcc_bw_sum = 0, lsr_ddr_bw_sum = 0;
#endif
	int i =0, rc = 0, bus_count = 0;
	unsigned long ctrl_freq;

	core = list_first_entry(&cvp_driver->cores, struct msm_cvp_core, list);

	hdev = core->device->hfi_device_data;
	clocks = &core->resources.clock_set;
	cl = &clocks->clock_tbl[clocks->count - 1];
	tbl = core->resources.allowed_clks_tbl;
	tbl_size = core->resources.allowed_clks_tbl_size;
	cvp_min_rate = tbl[0].clock_rate;
	cvp_max_rate = tbl[tbl_size - 1].clock_rate;

	for(bus_count = 0; bus_count < core->resources.bus_set.count; bus_count++)
	{
		if(!strcmp(core->resources.bus_set.bus_tbl[bus_count].name,"cvp-ddr")){
			bus = &core->resources.bus_set.bus_tbl[bus_count];
			max_bw = bus->range[1];
			//	min_bw = max_bw/10;
			/*As per TLM suggestion  minimum DDR BW required for
			AR viewer is 250* 1024 KBPS*/
			min_bw = 250*1024;
		}
		if(!strcmp(core->resources.bus_set.bus_tbl[bus_count].name,"lsr-llcc")){
#ifdef LSR_SPLIT_VOTING
			lsr_llcc_bus = &core->resources.bus_set.bus_tbl[bus_count];
			lsr_llcc_max_bw = lsr_llcc_bus->range[1];
			lsr_llcc_min_bw = lsr_llcc_bus->range[0];
#endif
		}
		if(!strcmp(core->resources.bus_set.bus_tbl[bus_count].name,"lsr-ddr")){
#ifdef LSR_SPLIT_VOTING
			lsr_ddr_bus = &core->resources.bus_set.bus_tbl[bus_count];
			lsr_ddr_max_bw = lsr_ddr_bus->range[1];
			lsr_ddr_min_bw = lsr_ddr_bus->range[0];
#endif
		}
	}
	if( !bus || !lsr_ddr_bus || !lsr_llcc_bus ){
		dprintk(CVP_ERR,"one of this bus node is NULL,  bus = 0x%x lsr_ddr_bus =0x%x lsr_llcc_bus=0x%x \n",
			bus, lsr_ddr_bus, lsr_llcc_bus);
		return -EINVAL;
	}
	aggregate_power_update(core, &nrt_pwr, &rt_pwr, cvp_max_rate);


	dprintk(CVP_PROF, "PwrUpdate nrt %u %u rt %u %u\n",
		nrt_pwr.core_sum, nrt_pwr.op_core_sum,
		rt_pwr.core_sum, rt_pwr.op_core_sum);



	if (rt_pwr.core_sum > cvp_max_rate) {
		dprintk(CVP_WARN, "%s clk vote out of range %lld\n",
			__func__, rt_pwr.core_sum);
		return -ENOTSUPP;
	}

	core_sum = rt_pwr.core_sum + nrt_pwr.core_sum;
	op_core_sum = (rt_pwr.op_core_sum >= nrt_pwr.op_core_sum) ?
		rt_pwr.op_core_sum : nrt_pwr.op_core_sum;

	core_sum = (core_sum >= op_core_sum) ?
		core_sum : op_core_sum;


	aggregate_lsr_clk_update(core,&lsr_nrt_pwr, &lsr_rt_pwr, cvp_max_rate);
	dprintk(CVP_PROF, "PwrUpdate LSR nrt %u %u LSR rt %u %u\n",
		lsr_nrt_pwr.core_sum, lsr_nrt_pwr.op_core_sum,
		lsr_rt_pwr.core_sum, lsr_rt_pwr.op_core_sum);
	if (lsr_nrt_pwr.core_sum > cvp_max_rate) {
		dprintk(CVP_WARN, "%s clk vote out of range %lld\n",
				__func__, lsr_nrt_pwr.core_sum);
			return -ENOTSUPP;
	}

	lsr_core_sum = lsr_rt_pwr.core_sum + lsr_nrt_pwr.core_sum;
			lsr_op_core_sum = (lsr_rt_pwr.op_core_sum >= lsr_nrt_pwr.op_core_sum) ?
			lsr_rt_pwr.op_core_sum : lsr_nrt_pwr.op_core_sum;

	lsr_core_sum = (lsr_core_sum >= lsr_op_core_sum) ?
				lsr_core_sum : lsr_op_core_sum;

	core_sum = (core_sum >= lsr_core_sum) ?
		core_sum : lsr_core_sum;

	if (core_sum > cvp_max_rate) {
		core_sum = cvp_max_rate;
	} else  if (core_sum <= cvp_min_rate) {
		core_sum = cvp_min_rate;
	} else {
		for (i = 1; i < tbl_size; i++)
			if (core_sum <= tbl[i].clock_rate)
				break;
		core_sum = tbl[i].clock_rate;
	}

	bw_sum = rt_pwr.bw_sum + nrt_pwr.bw_sum;
	bw_sum = bw_sum >> 10;
	bw_sum = (bw_sum > max_bw) ? max_bw : bw_sum;
        if(bw_sum) {
		bw_sum = (bw_sum < min_bw) ? min_bw : bw_sum;
	} else {
		//if bw_sum is 0 then vote for 1KB
                /* minimum BW need to be vote for DDR
		at the time of stop session. other wise
		FW will hang forever*/
		bw_sum = 1;
	}
#ifdef LSR_SPLIT_VOTING
	lsr_llcc_bw_sum = rt_pwr.lsr_llcc_bw_sum + nrt_pwr.lsr_llcc_bw_sum;
	lsr_ddr_bw_sum = rt_pwr.lsr_ddr_bw_sum + nrt_pwr.lsr_ddr_bw_sum;
#endif

	dprintk(CVP_PROF, "%s %lld %lld\n", __func__,
		core_sum, bw_sum);
#ifdef LSR_SPLIT_VOTING
	dprintk(CVP_PROF, "%s %lld %lld %lld %lld \n", __func__,
		core_sum, bw_sum, lsr_llcc_bw_sum, lsr_ddr_bw_sum );
#endif
	if (!cl->has_scaling) {
		dprintk(CVP_ERR, "Cannot scale CVP clock\n");
		return -EINVAL;
	}

	tmp = core->curr_freq;
	core->curr_freq = core_sum;
	core->orig_core_sum = core_sum;
	rc = msm_cvp_set_clocks(core);
	if (rc) {
		dprintk(CVP_ERR,
			"Failed to set clock rate %u %s: %d %s\n",
			core_sum, cl->name, rc, __func__);
		core->curr_freq = tmp;
		return rc;
	}

	ctrl_freq = (core->curr_freq*3)>>1;
	core->dyn_clk.conf_freq = core->curr_freq;
	for (i = 0; i < HFI_MAX_HW_THREADS; ++i) {
		core->dyn_clk.hi_ctrl_lim[i] = core->dyn_clk.sum_fps[i] ?
			ctrl_freq/core->dyn_clk.sum_fps[i] : 0;
		core->dyn_clk.lo_ctrl_lim[i] =
			core->dyn_clk.hi_ctrl_lim[i];
	}

	hdev->clk_freq = core->curr_freq;
	rc = msm_cvp_set_bw(bus, bw_sum);
#ifdef LSR_SPLIT_VOTING
	dprintk(CVP_PROF, "lsr_llcc_bw_sum = %d\n",lsr_llcc_bw_sum);
	dprintk(CVP_PROF, "lsr_ddr_bw_sum = %d\n",lsr_ddr_bw_sum);
	rc = msm_cvp_set_bw(lsr_llcc_bus,lsr_llcc_bw_sum);
	rc = msm_cvp_set_bw(lsr_ddr_bus,lsr_ddr_bw_sum);
#endif
	return rc;
}

int msm_cvp_update_power(struct msm_cvp_inst *inst)
{
	int rc = 0;
	struct msm_cvp_core *core;

	if (!inst) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return -EINVAL;
	}
	core = list_first_entry(&cvp_driver->cores, struct msm_cvp_core, list);
	if (!core) {
		dprintk(CVP_ERR, "%s: core is NULL", __func__);
		return -EINVAL;
	}

	mutex_lock(&core->clk_lock);
	rc = adjust_bw_freqs();
	mutex_unlock(&core->clk_lock);
	return rc;
}

int msm_cvp_session_delete(struct msm_cvp_inst *inst)
{
	return 0;
}

int msm_cvp_session_create(struct msm_cvp_inst *inst)
{
	int rc = 0;
	struct cvp_session_queue *sq = NULL;
	struct iris_hfi_device *dev = NULL;
	struct cvp_hfi_device *hdev = NULL;

	if (!inst || !inst->core)
		return -EINVAL;

	if (inst->state >= MSM_CVP_CLOSE_DONE)
		return -ECONNRESET;

	if (inst->state != MSM_CVP_CORE_INIT_DONE ||
		inst->state > MSM_CVP_OPEN_DONE) {
		dprintk(CVP_ERR,
			"%s Incorrect CVP state %d to create session\n",
			__func__, inst->state);
		return -EINVAL;
	}

	rc = msm_cvp_comm_try_state(inst, MSM_CVP_OPEN_DONE);
	if (rc) {
		dprintk(CVP_ERR,
			"Failed to move instance to open done state\n");
		goto fail_init;
	}

	rc = cvp_comm_set_arp_buffers(inst);
	if (rc) {
		dprintk(CVP_ERR,
				"Failed to set ARP buffers\n");
		goto fail_init;
	}

	cvp_sess_init_synx(inst);
	sq = &inst->session_queue;
	spin_lock(&sq->lock);
	sq->state = QUEUE_ACTIVE;
	spin_unlock(&sq->lock);

#ifndef DISABLE_3_0
	if (inst->prop.type == HFI_SESSION_LSR)
	{
		if(!lsr_session_enabled){
			rc = __interface_gpu_init();
			if(rc){
				dprintk(CVP_ERR, "(kgsl/gpu)_eva_interface failed\n");
				return -EINVAL;
			}
		lsr_session_enabled = true;
		}
	}
#endif
	spin_lock(&inst->core->resources.pm_qos.lock);
	inst->core->resources.pm_qos.off_vote_cnt++;
	hdev = inst->core->device;
	dev = hdev->hfi_device_data;
	spin_unlock(&inst->core->resources.pm_qos.lock);
	//vote only if off_vote_cnt == 1, i.e no need to vote for next sessions.
	if(inst->core->resources.pm_qos.off_vote_cnt == 1){
		call_hfi_op(hdev, pm_qos_update, hdev->hfi_device_data, dev->res->pm_qos.latency_us);
	}
fail_init:
	return rc;
}

static int session_state_check_init(struct msm_cvp_inst *inst)
{
	mutex_lock(&inst->lock);
	if (inst->state == MSM_CVP_OPEN || inst->state == MSM_CVP_OPEN_DONE) {
		mutex_unlock(&inst->lock);
		return 0;
	}
	mutex_unlock(&inst->lock);

	return msm_cvp_session_create(inst);
}

static int cvp_fence_thread_start(struct msm_cvp_inst *inst)
{
	u32 tnum = 0;
	u32 i = 0;
	int rc = 0;
	char tname[16];
	struct task_struct *thread;
	struct cvp_fence_queue *q;
	struct cvp_session_queue *sq;
	struct msm_cvp_core *core = NULL;
	struct msm_cvp_inst *s = NULL;

	if (!inst) {
		dprintk(CVP_ERR, "%s: invalid inst param\n", __func__);
		return -EINVAL;
	}

	core = list_first_entry(&cvp_driver->cores, struct msm_cvp_core, list);
	if (!core) {
		dprintk(CVP_ERR, "%s: core is NULL", __func__);
		return -EINVAL;
	}

	s = cvp_get_inst_validate(core, inst);
	if (!s){
		dprintk(CVP_ERR, "%s: Session is not valid\n", __func__);
		return -EINVAL;
	}

	if (!inst->prop.fthread_nr) {
		cvp_put_inst(inst);
		return 0;
	}

	q = &inst->fence_cmd_queue;
	mutex_lock(&q->lock);
	q->state = QUEUE_START;
	mutex_unlock(&q->lock);

	for (i = 0; i < inst->prop.fthread_nr; ++i) {
		if (!cvp_get_inst_validate(core, inst)) {
			rc = -ECONNRESET;
			goto exit;
		}

		snprintf(tname, sizeof(tname), "fthread_%d", tnum++);
		thread = kthread_run(cvp_fence_thread, inst, tname);
		if (!thread) {
			dprintk(CVP_ERR, "%s create %s fail", __func__, tname);
			rc = -ECHILD;
			goto exit;
		}
	}

	sq = &inst->session_queue_fence;
	spin_lock(&sq->lock);
	sq->state = QUEUE_START;
	spin_unlock(&sq->lock);

exit:
	if (rc) {
		mutex_lock(&q->lock);
		q->state = QUEUE_STOP;
		mutex_unlock(&q->lock);
		wake_up_all(&q->wq);
	}
	cvp_put_inst(inst);
	return rc;
}

static int cvp_fence_thread_stop(struct msm_cvp_inst *inst)
{
	struct cvp_fence_queue *q;
	struct cvp_session_queue *sq;

        if(!inst){
               dprintk(CVP_ERR, "%s: invalid params\n", __func__);
               return -EINVAL;
        }
	if (!inst->prop.fthread_nr)
		return 0;

	q = &inst->fence_cmd_queue;
	if(q->state == QUEUE_START){
		mutex_lock(&q->lock);
		q->state = QUEUE_STOP;
		mutex_unlock(&q->lock);
		if((q->wq.head.next)||(q->wq.head.prev)){
			wake_up_all(&q->wq);
		}
	}
	sq = &inst->session_queue_fence;

	if(sq->state == QUEUE_START){
		spin_lock(&sq->lock);
		sq->state = QUEUE_STOP;
		spin_unlock(&sq->lock);
		if((sq->wq.head.next)||(sq->wq.head.prev)){
			wake_up_all(&sq->wq);
		}
	}
	return 0;
}

static int msm_cvp_session_start(struct msm_cvp_inst *inst,
		struct eva_kmd_arg *arg)
{
	struct cvp_session_queue *sq;

	sq = &inst->session_queue;
	spin_lock(&sq->lock);
	if (sq->msg_count) {
		dprintk(CVP_ERR, "session start failed queue not empty%d\n",
			sq->msg_count);
		spin_unlock(&sq->lock);
		return -EINVAL;
	}
	sq->state = QUEUE_START;
	spin_unlock(&sq->lock);
#ifdef SPAD_UC_BOUNDRY
    if (inst->prop.type == HFI_SESSION_LSR)
    {
       dprintk(CVP_INFO, "msm_cvp_session_start : Calling spad activate ..\n");
       hdev = inst->core->device;
       call_hfi_op(hdev, spad_activate, hdev->hfi_device_data);
    }
	dprintk(CVP_CORE, "spad_activate enabled\n");
#endif
	return cvp_fence_thread_start(inst);
}

static int msm_cvp_session_stop(struct msm_cvp_inst *inst,
		struct eva_kmd_arg *arg)
{
	struct cvp_session_queue *sq;
	struct eva_kmd_session_control *sc = &arg->data.session_ctrl;
#ifdef SPAD_UC_BOUNDRY
    struct cvp_hfi_device *hdev;
#endif
	sq = &inst->session_queue;

	spin_lock(&sq->lock);
	if (sq->msg_count) {
		dprintk(CVP_ERR, "session stop incorrect: queue not empty%d\n",
			sq->msg_count);
		sc->ctrl_data[0] = sq->msg_count;
		spin_unlock(&sq->lock);
		return -EUCLEAN;
	}
	sq->state = QUEUE_STOP;

	pr_info(CVP_DBG_TAG "Stop session: %pK session_id = %d\n",
		"sess", inst, hash32_ptr(inst->session));
	spin_unlock(&sq->lock);

	wake_up_all(&inst->session_queue.wq);
#ifdef SPAD_UC_BOUNDRY
    if (inst->prop.type == HFI_SESSION_LSR)
    {
        dprintk(CVP_INFO, "msm_cvp_session_stop : Calling spad deactivate ..\n");
        hdev = inst->core->device;
        call_hfi_op(hdev, spad_deactivate, hdev->hfi_device_data);
    }
	dprintk(CVP_CORE, "spad_deactivate enabled \n");
#endif
	return cvp_fence_thread_stop(inst);
}

int msm_cvp_session_queue_stop(struct msm_cvp_inst *inst)
{
	struct cvp_session_queue *sq;

	sq = &inst->session_queue;

	spin_lock(&sq->lock);

	if (sq->state == QUEUE_STOP) {
		spin_unlock(&sq->lock);
		return 0;
	}

	sq->state = QUEUE_STOP;

	dprintk(CVP_SESS, "Stop session queue: %pK session_id = %d\n",
			inst, inst->sess_id);
	spin_unlock(&sq->lock);

	wake_up_all(&inst->session_queue.wq);

	return cvp_fence_thread_stop(inst);
}

static int msm_cvp_session_ctrl(struct msm_cvp_inst *inst,
		struct eva_kmd_arg *arg)
{
	struct eva_kmd_session_control *ctrl = &arg->data.session_ctrl;
	int rc = 0;
	unsigned int ctrl_type;

	ctrl_type = ctrl->ctrl_type;

	if (!inst && ctrl_type != SESSION_CREATE) {
		dprintk(CVP_ERR, "%s invalid session\n", __func__);
		return -EINVAL;
	}

	switch (ctrl_type) {
	case SESSION_STOP:
		rc = msm_cvp_session_stop(inst, arg);
		break;
	case SESSION_START:
		rc = msm_cvp_session_start(inst, arg);
		break;
	case SESSION_CREATE:
		rc = msm_cvp_session_create(inst);
		break;
	case SESSION_DELETE:
		rc = msm_cvp_session_delete(inst);
		break;
	case SESSION_INFO:
	default:
		dprintk(CVP_ERR, "%s Unsupported session ctrl%d\n",
			__func__, ctrl->ctrl_type);
		rc = -EINVAL;
	}
	return rc;
}

static unsigned int msm_cvp_get_hw_aggregate_cycles(enum hw_block hwblk)
{
	struct msm_cvp_core *core;
	struct msm_cvp_inst *inst;
	unsigned long cycles_sum = 0;

	core = list_first_entry(&cvp_driver->cores, struct msm_cvp_core, list);

	if (!core) {
		dprintk(CVP_ERR, "%s: invalid core\n", __func__);
		return -EINVAL;
	}

	mutex_lock(&core->clk_lock);
	list_for_each_entry(inst, &core->instances, list) {
		if (inst->state == MSM_CVP_CORE_INVALID ||
			inst->state == MSM_CVP_CORE_UNINIT ||
			!is_subblock_profile_existed(inst))
			continue;
		switch (hwblk) {
		case CVP_FDU:
		{
			cycles_sum += inst->prop.fdu_cycles;
			break;
		}
		case CVP_ICA:
		{
			cycles_sum += inst->prop.ica_cycles;
			break;
		}
		case CVP_MPU:
		{
			cycles_sum += inst->prop.mpu_cycles;
			break;
		}
		case CVP_OD:
		{
			cycles_sum += inst->prop.od_cycles;
			break;
		}
		case CVP_XRA:
		{
			cycles_sum += inst->prop.xra_cycles;
			break;
		}
#ifdef LSR_SPLIT_VOTING
		case LSR:
		{
			cycles_sum += inst->prop.lsr_cycles;
			break;
		}
#endif
		default:
			dprintk(CVP_ERR, "unrecognized hw block %d\n",
				hwblk);
			break;
		}
	}
	mutex_unlock(&core->clk_lock);
	cycles_sum = cycles_sum&0xFFFFFFFF;
	return (unsigned int)cycles_sum;
}

static int msm_cvp_get_sysprop(struct msm_cvp_inst *inst,
		struct eva_kmd_arg *arg)
{
	struct eva_kmd_sys_properties *props = &arg->data.sys_properties;
	struct cvp_hfi_device *hdev;
	struct iris_hfi_device *hfi;
	struct cvp_session_prop *session_prop;
	int i, rc = 0;

	if (!inst || !inst->core || !inst->core->device) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return -EINVAL;
	}

	hdev = inst->core->device;
	hfi = hdev->hfi_device_data;

	if (props->prop_num > MAX_KMD_PROP_NUM_PER_PACKET) {
		dprintk(CVP_ERR, "Too many properties %d to get\n",
			props->prop_num);
		return -E2BIG;
	}

	session_prop = &inst->prop;

	for (i = 0; i < props->prop_num; i++) {
		switch (props->prop_data[i].prop_type) {
		case EVA_KMD_PROP_HFI_VERSION:
		{
			props->prop_data[i].data = hfi->version;
			break;
		}
		case EVA_KMD_PROP_SESSION_DUMPOFFSET:
		{
			props->prop_data[i].data =
				session_prop->dump_offset;
			break;
		}
		case EVA_KMD_PROP_SESSION_DUMPSIZE:
		{
			props->prop_data[i].data =
				session_prop->dump_size;
			break;
		}
		case EVA_KMD_PROP_PWR_FDU:
		{
			props->prop_data[i].data =
				msm_cvp_get_hw_aggregate_cycles(CVP_FDU);
			break;
		}
		case EVA_KMD_PROP_PWR_ICA:
		{
			props->prop_data[i].data =
				msm_cvp_get_hw_aggregate_cycles(CVP_ICA);
			break;
		}
		case EVA_KMD_PROP_PWR_OD:
		{
			props->prop_data[i].data =
				msm_cvp_get_hw_aggregate_cycles(CVP_OD);
			break;
		}
		case EVA_KMD_PROP_PWR_XRA:
		{
			props->prop_data[i].data =
				msm_cvp_get_hw_aggregate_cycles(CVP_XRA);
			break;
		}
		case EVA_KMD_PROP_PWR_MPU:
		{
			props->prop_data[i].data =
				msm_cvp_get_hw_aggregate_cycles(CVP_MPU);
			break;
		}
#ifdef LSR_SPLIT_VOTING

		case EVA_KMD_PROP_PWR_LSR:
		{
			props->prop_data[i].data =
				msm_cvp_get_hw_aggregate_cycles(LSR);
			break;
		}

#endif
		default:
			dprintk(CVP_ERR, "unrecognized sys property %d\n",
				props->prop_data[i].prop_type);
			rc = -EFAULT;
		}
	}
	return rc;
}


int msm_eva_set_sw_pc(u32 data)
{
	struct iris_hfi_device *hfi_device = NULL;
	struct msm_cvp_core *core = NULL;
	int rc = 0;

	core = list_first_entry(&cvp_driver->cores, struct msm_cvp_core, list);
	if (core) {
		hfi_device = core->device->hfi_device_data;
		if ((hfi_device) && (hfi_device->res)) {
			hfi_device->res->sw_power_collapsible = (bool)data;
		} else {
			dprintk(CVP_ERR, "unable to fetch hfi_device\n");
			rc = -EINVAL;
		}
	} else {
		dprintk(CVP_ERR, "unable to fetch core\n");
		rc = -EINVAL;
	}
	return rc;
}


static int msm_cvp_set_sysprop(struct msm_cvp_inst *inst,
		struct eva_kmd_arg *arg)
{
	struct eva_kmd_sys_properties *props = &arg->data.sys_properties;
	struct eva_kmd_sys_property *prop_array;
	struct cvp_session_prop *session_prop;
	int i, rc = 0;

	if (!inst) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return -EINVAL;
	}

	if (props->prop_num > MAX_KMD_PROP_NUM_PER_PACKET) {
		dprintk(CVP_ERR, "Too many properties %d to set\n",
			props->prop_num);
		return -E2BIG;
	}

	prop_array = &arg->data.sys_properties.prop_data[0];
	session_prop = &inst->prop;

	for (i = 0; i < props->prop_num; i++) {
		switch (prop_array[i].prop_type) {
		case EVA_KMD_PROP_SESSION_TYPE:
			session_prop->type = prop_array[i].data;
			break;
		case EVA_KMD_PROP_SESSION_KERNELMASK:
			session_prop->kernel_mask = prop_array[i].data;
			break;
		case EVA_KMD_PROP_SESSION_PRIORITY:
			session_prop->priority = prop_array[i].data;
			break;
		case EVA_KMD_PROP_SESSION_SECURITY:
			session_prop->is_secure = prop_array[i].data;
			break;
		case EVA_KMD_PROP_SESSION_DSPMASK:
			session_prop->dsp_mask = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_FDU:
			session_prop->fdu_cycles = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_ICA:
			session_prop->ica_cycles =
				div_by_1dot5(prop_array[i].data);
			break;
		case EVA_KMD_PROP_PWR_OD:
			session_prop->od_cycles = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_MPU:
			session_prop->mpu_cycles = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_XRA:
			session_prop->xra_cycles = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_FW:
			session_prop->fw_cycles =
				div_by_1dot5(prop_array[i].data);
			break;
		case EVA_KMD_PROP_PWR_DDR:
			session_prop->ddr_bw = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_SYSCACHE:
			session_prop->ddr_cache = prop_array[i].data;
			break;
#ifdef LSR_SPLIT_VOTING
		case EVA_KMD_PROP_PWR_LSR:
			session_prop->lsr_cycles = prop_array[i].data;
			dprintk(CVP_PWR,"session_prop->lsr_cycles= %d", session_prop->lsr_cycles);
			break;
		case EVA_KMD_PROP_PWR_LSR_LLCC:
			session_prop->nBwLsr_LLCC = prop_array[i].data;
			dprintk(CVP_PWR,"session_prop->nBwLsr_LLCC = %d", session_prop->nBwLsr_LLCC);
			break;
		case EVA_KMD_PROP_PWR_LSR_DDR:
			session_prop->nBwLsr_Ddr = prop_array[i].data;
			dprintk(CVP_PWR,"session_prop->nBwLsr_Ddr = %d", session_prop->nBwLsr_Ddr);
			break;
#endif
		case EVA_KMD_PROP_PWR_FDU_OP:
			session_prop->fdu_op_cycles = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_ICA_OP:
			session_prop->ica_op_cycles =
				div_by_1dot5(prop_array[i].data);
			break;
		case EVA_KMD_PROP_PWR_OD_OP:
			session_prop->od_op_cycles = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_MPU_OP:
			session_prop->mpu_op_cycles = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_XRA_OP:
			session_prop->xra_op_cycles = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_FW_OP:
			session_prop->fw_op_cycles =
				div_by_1dot5(prop_array[i].data);
			break;
		case EVA_KMD_PROP_PWR_DDR_OP:
			session_prop->ddr_op_bw = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_SYSCACHE_OP:
			session_prop->ddr_op_cache = prop_array[i].data;
			break;
#ifdef LSR_SPLIT_VOTING
		case EVA_KMD_PROP_PWR_LSR_OP:
			session_prop->lsr_op_cycles = prop_array[i].data;
			dprintk(CVP_DBG," lsr_op_cycles = %d", session_prop->lsr_op_cycles);
			break;
		case EVA_KMD_PROP_PWR_LSR_LLCC_OP:
			session_prop->nOpBwLsr_LLCC = prop_array[i].data;
			dprintk(CVP_DBG,"nOpBwLsr_LLCC = %d", session_prop->nOpBwLsr_LLCC);
			break;
		case EVA_KMD_PROP_PWR_LSR_DDR_OP:
			session_prop->nOpBwLsr_Ddr = prop_array[i].data;
			dprintk(CVP_DBG,"nOpBwLsr_Ddr= %d", session_prop->nOpBwLsr_Ddr);
			break;
#endif
		case EVA_KMD_PROP_PWR_FPS_FDU:
			session_prop->fps[HFI_HW_FDU] = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_FPS_MPU:
			session_prop->fps[HFI_HW_MPU] = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_FPS_OD:
			session_prop->fps[HFI_HW_OD] = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_FPS_ICA:
			session_prop->fps[HFI_HW_ICA] = prop_array[i].data;
			break;
#ifdef 	LSR_SPLIT_VOTING
		case EVA_KMD_PROP_PWR_FPS_LSR:
			session_prop->fps[HFI_HW_LSR] = prop_array[i].data;
			dprintk(CVP_DBG,"session_prop->fps[HFI_HW_LSR] = %d", session_prop->fps[HFI_HW_LSR]);
			break;
#endif
		case EVA_KMD_PROP_PWR_FPS_XRA:
			session_prop->fps[HFI_HW_XRA] = prop_array[i].data;
			break;
		case EVA_KMD_PROP_SESSION_DUMPOFFSET:
			session_prop->dump_offset = prop_array[i].data;
			break;
		case EVA_KMD_PROP_SESSION_DUMPSIZE:
			session_prop->dump_size = prop_array[i].data;
			break;
		case EVA_KMD_PROP_PWR_SW_PC:
			rc = msm_eva_set_sw_pc(prop_array[i].data);
			break;

		default:
			dprintk(CVP_ERR,
				"unrecognized sys property to set %d\n",
				prop_array[i].prop_type);
			rc = -EFAULT;
		}
	}
	return rc;
}

static int cvp_drain_fence_sched_list(struct msm_cvp_inst *inst)
{
	unsigned long wait_time;
	struct cvp_fence_queue *q;
	struct cvp_fence_command *f;
	int rc = 0;
	int count = 0, max_count = 0;
	u64 ktid;

	q = &inst->fence_cmd_queue;

	mutex_lock(&q->lock);
	list_for_each_entry(f, &q->sched_list, list) {
		ktid = f->pkt->client_data.kdata & (FENCE_BIT - 1);
		dprintk(CVP_SYNX, "%s: frame %llu %llu is in sched_list\n",
			__func__, ktid, f->frame_id);
		++count;
	}
	mutex_unlock(&q->lock);
	wait_time = count * CVP_MAX_WAIT_TIME * 1000;

	dprintk(CVP_SYNX, "%s: wait %d us for %d fence command\n",
			__func__, wait_time, count);

	count = 0;
	max_count = wait_time / 100;

retry:
	mutex_lock(&q->lock);
	if (list_empty(&q->sched_list)) {
		mutex_unlock(&q->lock);
		return rc;
	}

	mutex_unlock(&q->lock);
	usleep_range(100, 200);
	++count;
	if (count < max_count) {
		goto retry;
	} else {
		rc = -ETIMEDOUT;
		dprintk(CVP_ERR, "%s: timed out!\n", __func__);
	}

	return rc;
}

static void cvp_clean_fence_queue(struct msm_cvp_inst *inst, int synx_state)
{
	struct cvp_fence_queue *q;
	struct cvp_fence_command *f, *d;
	u64 ktid;

	q = &inst->fence_cmd_queue;

	mutex_lock(&q->lock);
	q->mode = OP_DRAINING;

	list_for_each_entry_safe(f, d, &q->wait_list, list) {
		ktid = f->pkt->client_data.kdata & (FENCE_BIT - 1);

		dprintk(CVP_SYNX, "%s: (%#x) flush frame %llu %llu wait_list\n",
			__func__, inst->sess_id, ktid, f->frame_id);

		list_del_init(&f->list);
		msm_cvp_unmap_frame(inst, f->pkt->client_data.kdata);
		cvp_cancel_synx(inst, CVP_OUTPUT_SYNX, f, synx_state);
		cvp_release_synx(inst, f);
		cvp_free_fence_data(f);
	}

	list_for_each_entry(f, &q->sched_list, list) {
		ktid = f->pkt->client_data.kdata & (FENCE_BIT - 1);

		dprintk(CVP_SYNX, "%s: (%#x)flush frame %llu %llu sched_list\n",
			__func__, inst->sess_id, ktid, f->frame_id);
		cvp_cancel_synx(inst, CVP_INPUT_SYNX, f, synx_state);
	}

	mutex_unlock(&q->lock);
}

int cvp_clean_session_queues(struct msm_cvp_inst *inst)
{
	struct cvp_fence_queue *q;
	struct cvp_session_queue *sq;
	u32 count = 0, max_retries = 100;

	q = &inst->fence_cmd_queue;
	mutex_lock(&q->lock);
	if (q->state == QUEUE_START) {
		mutex_unlock(&q->lock);
	#if IS_REACHABLE(CONFIG_MSM_GLOBAL_SYNX)
	cvp_clean_fence_queue(inst, SYNX_STATE_SIGNALED_ERROR);
	#elif IS_REACHABLE(CONFIG_MSM_GLOBAL_SYNX_V2)
	cvp_clean_fence_queue(inst, SYNX_STATE_SIGNALED_CANCEL);
	#endif
	} else {
		dprintk(CVP_WARN, "Incorrect fence cmd queue state %d\n",
			q->state);
		mutex_unlock(&q->lock);
	}

	cvp_fence_thread_stop(inst);

	/* Waiting for all output synx sent */
retry:
	mutex_lock(&q->lock);
	if (list_empty(&q->sched_list)) {
		mutex_unlock(&q->lock);
		return 0;
	}
	mutex_unlock(&q->lock);
	usleep_range(500, 1000);
	if (++count > max_retries)
		return -EBUSY;

	goto retry;

	sq = &inst->session_queue_fence;
	spin_lock(&sq->lock);
	sq->state = QUEUE_INVALID;
	spin_unlock(&sq->lock);
}

static int cvp_flush_all(struct msm_cvp_inst *inst)
{
	int rc = 0;
	struct msm_cvp_inst *s;
	struct cvp_fence_queue *q;
	struct cvp_hfi_device *hdev;

	if (!inst || !inst->core) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return -EINVAL;
	}

	s = cvp_get_inst_validate(inst->core, inst);
	if (!s)
		return -ECONNRESET;

	dprintk(CVP_SESS, "session %llx (%#x)flush all starts\n",
			inst, hash32_ptr(inst->session));
	q = &inst->fence_cmd_queue;
	hdev = inst->core->device;

	cvp_clean_fence_queue(inst, SYNX_STATE_SIGNALED_CANCEL);

	dprintk(CVP_SESS, "%s: (%#x) send flush to fw\n",
			__func__, inst->sess_id);

	/* Send flush to FW */
	rc = call_hfi_op(hdev, session_flush, (void *)inst->session);
	if (rc) {
		dprintk(CVP_WARN, "%s: continue flush without fw. rc %d\n",
		__func__, rc);
		goto exit;
	}

	/* Wait for FW response */
	rc = wait_for_sess_signal_receipt(inst, HAL_SESSION_FLUSH_DONE);
	if (rc)
		dprintk(CVP_WARN, "%s: wait for signal failed, rc %d\n",
		__func__, rc);

	dprintk(CVP_SESS, "%s: (%#x) received flush from fw\n",
			__func__, inst->sess_id);

exit:
	rc = cvp_drain_fence_sched_list(inst);

	mutex_lock(&q->lock);
	q->mode = OP_NORMAL;
	mutex_unlock(&q->lock);

	cvp_put_inst(s);
	return rc;
}

int msm_cvp_handle_syscall(struct msm_cvp_inst *inst, struct eva_kmd_arg *arg)
{
	int rc = 0;

	if (!inst || !arg) {
		dprintk(CVP_ERR, "%s: invalid args\n", __func__);
		return -EINVAL;
	}
	dprintk(CVP_HFI, "%s: arg->type = %x", __func__, arg->type);

	if (arg->type != EVA_KMD_SESSION_CONTROL &&
		arg->type != EVA_KMD_SET_SYS_PROPERTY &&
		arg->type != EVA_KMD_GET_SYS_PROPERTY) {

		rc = session_state_check_init(inst);
		if (rc) {
			dprintk(CVP_ERR,
				"Incorrect session state %d for command %#x",
				inst->state, arg->type);
			return rc;
		}
	}

	switch (arg->type) {
	case EVA_KMD_GET_SESSION_INFO:
	{
		struct eva_kmd_session_info *session =
			(struct eva_kmd_session_info *)&arg->data.session;

		rc = msm_cvp_get_session_info(inst, &session->session_id);
		break;
	}
	case EVA_KMD_UPDATE_POWER:
	{
		rc = msm_cvp_update_power(inst);
		break;
	}
	case EVA_KMD_REGISTER_BUFFER:
	{
		struct eva_kmd_buffer *buf =
			(struct eva_kmd_buffer *)&arg->data.regbuf;

		rc = msm_cvp_register_buffer(inst, buf);
		break;
	}
	case EVA_KMD_UNREGISTER_BUFFER:
	{
		struct eva_kmd_buffer *buf =
			(struct eva_kmd_buffer *)&arg->data.unregbuf;

		rc = msm_cvp_unregister_buffer(inst, buf);
		break;
	}
	case EVA_KMD_RECEIVE_MSG_PKT:
	{
		struct eva_kmd_hfi_packet *out_pkt =
			(struct eva_kmd_hfi_packet *)&arg->data.hfi_pkt;
		rc = msm_cvp_session_receive_hfi(inst, out_pkt);
		break;
	}
	case EVA_KMD_SEND_CMD_PKT:
	{
		struct eva_kmd_hfi_packet *in_pkt =
			(struct eva_kmd_hfi_packet *)&arg->data.hfi_pkt;

		rc = msm_cvp_session_process_hfi(inst, in_pkt,
				arg->buf_offset, arg->buf_num);
		break;
	}
	case EVA_KMD_SEND_FENCE_CMD_PKT:
	{
		rc = msm_cvp_session_process_hfi_fence(inst, arg);
		break;
	}
	case EVA_KMD_SESSION_CONTROL:
		rc = msm_cvp_session_ctrl(inst, arg);
		break;
	case EVA_KMD_GET_SYS_PROPERTY:
		rc = msm_cvp_get_sysprop(inst, arg);
		break;
	case EVA_KMD_SET_SYS_PROPERTY:
		rc = msm_cvp_set_sysprop(inst, arg);
		break;
	case EVA_KMD_FLUSH_ALL:
		rc = cvp_flush_all(inst);
		break;
	case EVA_KMD_FLUSH_FRAME:
		dprintk(CVP_WARN, "EVA_KMD_FLUSH_FRAME IOCTL deprecated\n");
		rc = 0;
		break;
	default:
		dprintk(CVP_HFI, "%s: unknown arg type %#x\n",
				__func__, arg->type);
		rc = -ENOTSUPP;
		break;
	}

	return rc;
}

int msm_cvp_session_deinit(struct msm_cvp_inst *inst)
{
	int rc = 0;
	struct cvp_hal_session *session;

	if (!inst || !inst->core) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return -EINVAL;
	}
	dprintk(CVP_SESS, "%s: inst %pK (%#x)\n", __func__,
		inst, inst->sess_id);

	session = (struct cvp_hal_session *)get_sessObj_from_idr(inst);
	if (!session || session != inst->session)
		return -EINVAL;

	rc = msm_cvp_comm_try_state(inst, MSM_CVP_CLOSE_DONE);
	if (rc)
		dprintk(CVP_ERR, "%s: close failed\n", __func__);

	rc = msm_cvp_session_deinit_buffers(inst);
	return rc;
}

int msm_cvp_session_init(struct msm_cvp_inst *inst)
{
	int rc = 0;

	if (!inst) {
		dprintk(CVP_ERR, "%s: invalid params\n", __func__);
		return -EINVAL;
	}

	dprintk(CVP_SESS, "%s: inst %pK (%#x)\n", __func__,
		inst, inst->sess_id);

	/* set default frequency */
	inst->clk_data.core_id = 0;
	inst->clk_data.min_freq = 1000;
	inst->clk_data.ddr_bw = 1000;
	inst->clk_data.sys_cache_bw = 1000;

	inst->prop.type = 1;
	inst->prop.kernel_mask = 0xFFFFFFFF;
	inst->prop.priority = 0;
	inst->prop.is_secure = 0;
	inst->prop.dsp_mask = 0;
	inst->prop.fthread_nr = 3;

	return rc;
}
