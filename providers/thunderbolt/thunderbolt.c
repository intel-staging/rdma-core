// SPDX-License-Identifier: GPL-2.0 or BSD-3-Clause
/*
 * RDMA over USB4/Thunderbolt
 *
 * Copyright (C) 2026, Intel Corporation
 */

#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

#include <sys/mman.h>

#include <infiniband/driver.h>
#include <infiniband/kern-abi.h>
#include <infiniband/verbs.h>

#include <rdma/thunderbolt-abi.h>

#include <kernel-abi/thunderbolt-abi.h>

/* The queue indices and CQE flags are shared with the kernel */
typedef _Atomic(uint32_t) tb_atomic_t;

DECLARE_DRV_CMD(tb_cmd_create_cq, IB_USER_VERBS_CMD_CREATE_CQ,
		tbrdma_create_cq, tbrdma_create_cq_resp);
DECLARE_DRV_CMD(tb_cmd_create_cq_ex, IB_USER_VERBS_EX_CMD_CREATE_CQ,
		tbrdma_create_cq, tbrdma_create_cq_resp);
DECLARE_DRV_CMD(tb_cmd_create_qp, IB_USER_VERBS_CMD_CREATE_QP,
		tbrdma_create_qp, tbrdma_create_qp_resp);
DECLARE_DRV_CMD(tb_cmd_create_qp_ex, IB_USER_VERBS_EX_CMD_CREATE_QP,
		tbrdma_create_qp, tbrdma_create_qp_resp);

enum {
	TB_WC_FLAGS = IBV_WC_EX_WITH_BYTE_LEN | IBV_WC_EX_WITH_QP_NUM,
};

struct tb_context {
	struct verbs_context base_ctx;
	bool has_max_latency;
	uint32_t max_latency_us;
};

struct tb_cq {
	struct verbs_cq vcq;
	pthread_spinlock_t lock;
	void *map;
	size_t map_size;
	struct tbrdma_queue *hdr;
	struct tbrdma_cqe *cqes;
	struct tbrdma_cqe *cur;
	uint32_t entries;
	uint32_t cons;
	uint32_t next;
	uint32_t prod;
};

struct tb_wq {
	pthread_spinlock_t lock;
	struct tbrdma_queue *hdr;
	struct tbrdma_wqe *wqes;
	uint32_t entries;
	uint32_t stride;
	uint32_t max_sge;
	uint32_t prod;
	/* Producer index and error of the current ibv_wr_start() batch */
	uint32_t cur;
	int err;
	bool need_sge;
};

struct tb_qp {
	struct verbs_qp vqp;
	void *map;
	size_t map_size;
	struct tb_wq sq;
	struct tb_wq rq;
};

static struct tb_cq *to_tb_cq(struct ibv_cq *ibcq)
{
	return container_of(ibcq, struct tb_cq, vcq.cq);
}

static struct tb_cq *to_tb_cq_ex(struct ibv_cq_ex *ibcq)
{
	return container_of(ibcq, struct tb_cq, vcq.cq_ex);
}

static struct tb_context *to_tb_ctx(struct ibv_context *ibctx)
{
	return container_of(ibctx, struct tb_context, base_ctx.context);
}

static struct tb_qp *to_tb_qp(struct ibv_qp *ibqp)
{
	return container_of(ibqp, struct tb_qp, vqp.qp);
}

static struct tb_qp *to_tb_qp_ex(struct ibv_qp_ex *ibqp)
{
	return container_of(ibqp, struct tb_qp, vqp.qp_ex);
}

static void tb_free_context(struct ibv_context *ibctx)
{
	struct verbs_context *ctx = verbs_get_ctx(ibctx);

	verbs_uninit_context(ctx);
	free(container_of(ctx, struct tb_context, base_ctx));
}

static int tb_query_device(struct ibv_context *context,
			   const struct ibv_query_device_ex_input *input,
			   struct ibv_device_attr_ex *attr, size_t attr_size)
{
	struct ib_uverbs_ex_query_device_resp resp;
	size_t resp_size = sizeof(resp);

	return ibv_cmd_query_device_any(context, input, attr, attr_size, &resp,
					&resp_size);
}

static int tb_query_port(struct ibv_context *context, uint8_t port,
			 struct ibv_port_attr *attr)
{
	struct ibv_query_port cmd;

	return ibv_cmd_query_port(context, port, attr, &cmd, sizeof(cmd));
}

static struct ibv_pd *tb_alloc_pd(struct ibv_context *context)
{
	struct ib_uverbs_alloc_pd_resp resp;
	struct ibv_alloc_pd cmd;
	struct ibv_pd *pd;

	pd = calloc(1, sizeof(*pd));
	if (!pd)
		return NULL;

	if (ibv_cmd_alloc_pd(context, pd, &cmd, sizeof(cmd), &resp,
			     sizeof(resp))) {
		free(pd);
		return NULL;
	}

	return pd;
}

static int tb_free_pd(struct ibv_pd *pd)
{
	int ret;

	ret = ibv_cmd_dealloc_pd(pd);
	if (ret)
		return ret;

	free(pd);
	return 0;
}

static struct ibv_mr *tb_reg_mr(struct ibv_pd *pd, void *addr, size_t length,
				uint64_t hca_va, int access)
{
	struct ib_uverbs_reg_mr_resp resp;
	struct ibv_reg_mr cmd;
	struct verbs_mr *vmr;
	int ret;

	vmr = calloc(1, sizeof(*vmr));
	if (!vmr)
		return NULL;

	ret = ibv_cmd_reg_mr(pd, addr, length, hca_va, access, vmr, &cmd,
			     sizeof(cmd), &resp, sizeof(resp));
	if (ret) {
		free(vmr);
		return NULL;
	}

	return &vmr->ibv_mr;
}

static struct ibv_mr *tb_reg_dmabuf_mr(struct ibv_pd *pd, uint64_t offset,
				       size_t length, uint64_t iova, int fd,
				       int access)
{
	struct verbs_mr *vmr;

	vmr = calloc(1, sizeof(*vmr));
	if (!vmr)
		return NULL;

	if (ibv_cmd_reg_dmabuf_mr(pd, offset, length, iova, fd, access, vmr,
				  NULL)) {
		free(vmr);
		return NULL;
	}

	return &vmr->ibv_mr;
}

static int tb_dereg_mr(struct verbs_mr *vmr)
{
	int ret;

	ret = ibv_cmd_dereg_mr(vmr);
	if (ret)
		return ret;

	free(vmr);
	return 0;
}

static int tb_cq_map(struct tb_cq *cq, struct ibv_context *context,
		     const struct tbrdma_create_cq_resp *resp)
{
	cq->map = mmap(NULL, resp->size, PROT_READ | PROT_WRITE, MAP_SHARED,
		       context->cmd_fd, resp->offset);
	if (cq->map == MAP_FAILED)
		return -1;

	pthread_spin_init(&cq->lock, PTHREAD_PROCESS_PRIVATE);
	cq->map_size = resp->size;
	cq->hdr = cq->map;
	cq->cqes = (struct tbrdma_cqe *)(cq->hdr + 1);
	cq->entries = resp->entries;
	return 0;
}

static struct ibv_cq *tb_create_cq(struct ibv_context *context, int cqe,
				   struct ibv_comp_channel *channel,
				   int comp_vector)
{
	struct tb_cmd_create_cq_resp resp = {};
	struct tb_cmd_create_cq cmd = {};
	struct tb_cq *cq;

	cq = calloc(1, sizeof(*cq));
	if (!cq)
		return NULL;

	if (ibv_cmd_create_cq(context, cqe, channel, comp_vector, &cq->vcq.cq,
			      &cmd.ibv_cmd, sizeof(cmd), &resp.ibv_resp,
			      sizeof(resp)))
		goto err_free;

	if (tb_cq_map(cq, context, &resp.drv_payload))
		goto err_destroy;

	return &cq->vcq.cq;

err_destroy:
	ibv_cmd_destroy_cq(&cq->vcq.cq);
err_free:
	free(cq);
	return NULL;
}

/* Called with cq->lock held */
static int tb_cq_load_prod(struct tb_cq *cq)
{
	/* Pairs with the release in the kernel once the entries are written */
	cq->prod = atomic_load_explicit((tb_atomic_t *)&cq->hdr->prod,
					memory_order_acquire);
	if (cq->prod - cq->cons > cq->entries)
		return EIO;
	return cq->next == cq->prod ? ENOENT : 0;
}

/* Called with cq->lock held */
static void tb_cq_read(struct tb_cq *cq)
{
	cq->cur = &cq->cqes[cq->next & (cq->entries - 1)];
	cq->vcq.cq_ex.wr_id = cq->cur->wr_id;
	cq->vcq.cq_ex.status = cq->cur->status;
	cq->next++;
}

static int tb_start_poll(struct ibv_cq_ex *ibcq,
			 struct ibv_poll_cq_attr *attr)
{
	struct tb_cq *cq = to_tb_cq_ex(ibcq);
	int ret;

	if (attr->comp_mask)
		return EINVAL;

	pthread_spin_lock(&cq->lock);

	cq->next = cq->cons;
	ret = tb_cq_load_prod(cq);
	if (ret) {
		pthread_spin_unlock(&cq->lock);
		return ret;
	}

	tb_cq_read(cq);
	return 0;
}

static int tb_next_poll(struct ibv_cq_ex *ibcq)
{
	struct tb_cq *cq = to_tb_cq_ex(ibcq);
	int ret;

	if (cq->next == cq->prod) {
		ret = tb_cq_load_prod(cq);
		if (ret)
			return ret;
	}

	tb_cq_read(cq);
	return 0;
}

static void tb_end_poll(struct ibv_cq_ex *ibcq)
{
	struct tb_cq *cq = to_tb_cq_ex(ibcq);

	/* Lets the kernel reuse the entries */
	if (cq->next != cq->cons) {
		cq->cons = cq->next;
		atomic_store_explicit((tb_atomic_t *)&cq->hdr->cons, cq->cons,
				      memory_order_release);
	}

	pthread_spin_unlock(&cq->lock);
}

static enum ibv_wc_opcode tb_read_opcode(struct ibv_cq_ex *ibcq)
{
	return to_tb_cq_ex(ibcq)->cur->opcode;
}

static uint32_t tb_read_vendor_err(struct ibv_cq_ex *ibcq)
{
	return 0;
}

static uint32_t tb_read_byte_len(struct ibv_cq_ex *ibcq)
{
	return to_tb_cq_ex(ibcq)->cur->byte_len;
}

static uint32_t tb_read_qp_num(struct ibv_cq_ex *ibcq)
{
	return to_tb_cq_ex(ibcq)->cur->qp_num;
}

static unsigned int tb_read_wc_flags(struct ibv_cq_ex *ibcq)
{
	return 0;
}

static struct ibv_cq_ex *tb_create_cq_ex(struct ibv_context *context,
					 struct ibv_cq_init_attr_ex *attr)
{
	struct tb_cmd_create_cq_ex_resp resp = {};
	struct tb_cmd_create_cq_ex cmd = {};
	struct ibv_cq_ex *cq_ex;
	struct tb_cq *cq;
	int ret;

	if ((attr->comp_mask & ~IBV_CQ_INIT_ATTR_MASK_FLAGS) ||
	    (attr->wc_flags & ~TB_WC_FLAGS)) {
		errno = EOPNOTSUPP;
		return NULL;
	}

	cq = calloc(1, sizeof(*cq));
	if (!cq) {
		errno = ENOMEM;
		return NULL;
	}

	ret = ibv_cmd_create_cq_ex(context, attr, NULL, &cq->vcq, &cmd.ibv_cmd,
				   sizeof(cmd), &resp.ibv_resp, sizeof(resp), 0);
	if (ret) {
		errno = ret;
		goto err_free;
	}

	if (tb_cq_map(cq, context, &resp.drv_payload))
		goto err_destroy;

	cq_ex = &cq->vcq.cq_ex;
	cq_ex->start_poll = tb_start_poll;
	cq_ex->next_poll = tb_next_poll;
	cq_ex->end_poll = tb_end_poll;
	cq_ex->read_opcode = tb_read_opcode;
	cq_ex->read_vendor_err = tb_read_vendor_err;
	cq_ex->read_wc_flags = tb_read_wc_flags;
	if (attr->wc_flags & IBV_WC_EX_WITH_BYTE_LEN)
		cq_ex->read_byte_len = tb_read_byte_len;
	if (attr->wc_flags & IBV_WC_EX_WITH_QP_NUM)
		cq_ex->read_qp_num = tb_read_qp_num;

	return cq_ex;

err_destroy:
	ret = errno;
	ibv_cmd_destroy_cq(&cq->vcq.cq);
	errno = ret;
err_free:
	free(cq);
	return NULL;
}

static int tb_destroy_cq(struct ibv_cq *ibcq)
{
	struct tb_cq *cq = to_tb_cq(ibcq);
	int ret;

	ret = ibv_cmd_destroy_cq(ibcq);
	if (ret)
		return ret;

	munmap(cq->map, cq->map_size);
	pthread_spin_destroy(&cq->lock);
	free(cq);
	return 0;
}

static int tb_poll_cq(struct ibv_cq *ibcq, int ne, struct ibv_wc *wc)
{
	struct tb_cq *cq = to_tb_cq(ibcq);
	uint32_t prod;
	int n;

	pthread_spin_lock(&cq->lock);

	/* Pairs with the release in the kernel once the entries are written */
	prod = atomic_load_explicit((tb_atomic_t *)&cq->hdr->prod,
				    memory_order_acquire);
	if (prod - cq->cons > cq->entries) {
		pthread_spin_unlock(&cq->lock);
		return -EIO;
	}

	for (n = 0; n < ne && cq->cons != prod; n++) {
		struct tbrdma_cqe *cqe = &cq->cqes[cq->cons & (cq->entries - 1)];

		memset(&wc[n], 0, sizeof(wc[n]));
		wc[n].wr_id = cqe->wr_id;
		wc[n].status = cqe->status;
		wc[n].opcode = cqe->opcode;
		wc[n].byte_len = cqe->byte_len;
		wc[n].qp_num = cqe->qp_num;
		cq->cons++;
	}

	/* Lets the kernel reuse the entries */
	if (n)
		atomic_store_explicit((tb_atomic_t *)&cq->hdr->cons, cq->cons,
				      memory_order_release);

	pthread_spin_unlock(&cq->lock);
	return n;
}

static void tb_wq_init(struct tb_wq *wq, void *addr, uint32_t entries,
		       uint32_t max_sge)
{
	pthread_spin_init(&wq->lock, PTHREAD_PROCESS_PRIVATE);
	wq->hdr = addr;
	wq->wqes = (void *)(wq->hdr + 1);
	wq->entries = entries;
	wq->max_sge = max_sge;
	wq->stride = 1 + max_sge;
}

static void tb_qp_init_cmd(struct tb_context *ctx, struct tbrdma_create_qp *cmd)
{
	if (ctx->has_max_latency) {
		cmd->comp_mask |= TBRDMA_CREATE_QP_MAX_LATENCY;
		cmd->max_latency_us = ctx->max_latency_us;
	}
}

static int tb_qp_map(struct tb_qp *qp, struct ibv_context *context,
		     const struct tbrdma_create_qp_resp *resp,
		     const struct ibv_qp_cap *cap)
{
	qp->map = mmap(NULL, resp->size, PROT_READ | PROT_WRITE, MAP_SHARED,
		       context->cmd_fd, resp->offset);
	if (qp->map == MAP_FAILED)
		return -1;

	qp->map_size = resp->size;
	tb_wq_init(&qp->sq, qp->map, resp->sq_entries, cap->max_send_sge);
	tb_wq_init(&qp->rq, (uint8_t *)qp->map + resp->rq_offset,
		   resp->rq_entries, cap->max_recv_sge);
	return 0;
}

static struct ibv_qp *tb_create_qp(struct ibv_pd *pd,
				   struct ibv_qp_init_attr *attr)
{
	struct tb_cmd_create_qp_resp resp = {};
	struct tb_cmd_create_qp cmd = {};
	struct tb_qp *qp;

	qp = calloc(1, sizeof(*qp));
	if (!qp)
		return NULL;

	tb_qp_init_cmd(to_tb_ctx(pd->context), &cmd.drv_payload);

	if (ibv_cmd_create_qp(pd, &qp->vqp.qp, attr, &cmd.ibv_cmd, sizeof(cmd),
			      &resp.ibv_resp, sizeof(resp)))
		goto err_free;

	if (tb_qp_map(qp, pd->context, &resp.drv_payload, &attr->cap))
		goto err_destroy;

	return &qp->vqp.qp;

err_destroy:
	ibv_cmd_destroy_qp(&qp->vqp.qp);
err_free:
	free(qp);
	return NULL;
}

static int tb_query_qp(struct ibv_qp *qp, struct ibv_qp_attr *attr,
		       int attr_mask, struct ibv_qp_init_attr *init_attr)
{
	struct ibv_query_qp cmd = {};

	return ibv_cmd_query_qp(qp, attr, attr_mask, init_attr, &cmd,
				sizeof(cmd));
}

static int tb_modify_qp(struct ibv_qp *qp, struct ibv_qp_attr *attr,
			int attr_mask)
{
	struct ibv_modify_qp cmd = {};

	return ibv_cmd_modify_qp(qp, attr, attr_mask, &cmd, sizeof(cmd));
}

static int tb_destroy_qp(struct ibv_qp *ibqp)
{
	struct tb_qp *qp = to_tb_qp(ibqp);
	int ret;

	ret = ibv_cmd_destroy_qp(ibqp);
	if (ret)
		return ret;

	munmap(qp->map, qp->map_size);
	pthread_spin_destroy(&qp->sq.lock);
	pthread_spin_destroy(&qp->rq.lock);
	free(qp);
	return 0;
}

static struct tbrdma_wqe *tb_wq_entry(struct tb_wq *wq, uint32_t idx)
{
	return &wq->wqes[(idx & (wq->entries - 1)) * wq->stride];
}

/* Called with wq->lock held */
static int tb_wq_reserve(struct tb_wq *wq, uint32_t idx,
			 struct tbrdma_wqe **wqe)
{
	uint32_t cons;

	cons = atomic_load_explicit((tb_atomic_t *)&wq->hdr->cons,
				    memory_order_acquire);
	if (idx - cons >= wq->entries)
		return ENOMEM;

	*wqe = tb_wq_entry(wq, idx);
	return 0;
}

static void tb_wqe_set_sge(struct tbrdma_wqe *wqe,
			   const struct ibv_sge *sg_list, size_t num_sge)
{
	size_t i;

	wqe->num_sge = num_sge;
	for (i = 0; i < num_sge; i++) {
		wqe->sge[i].addr = sg_list[i].addr;
		wqe->sge[i].length = sg_list[i].length;
		wqe->sge[i].lkey = sg_list[i].lkey;
	}
}

/* Called with wq->lock held */
static int tb_wq_post(struct tb_wq *wq, uint64_t wr_id, uint32_t send_flags,
		      const struct ibv_sge *sg_list, int num_sge)
{
	struct tbrdma_wqe *wqe;
	int ret;

	if (num_sge < 0 || (uint32_t)num_sge > wq->max_sge)
		return EINVAL;
	ret = tb_wq_reserve(wq, wq->prod, &wqe);
	if (ret)
		return ret;

	wqe->wr_id = wr_id;
	wqe->send_flags = send_flags;
	tb_wqe_set_sge(wqe, sg_list, num_sge);

	/* Each one is published right away so the kernel can start sending */
	wq->prod++;
	atomic_store_explicit((tb_atomic_t *)&wq->hdr->prod, wq->prod,
			      memory_order_release);
	return 0;
}

/* There is no way to send an empty frame */
static bool tb_sge_empty(const struct ibv_sge *sg_list, size_t num_sge)
{
	size_t i;

	for (i = 0; i < num_sge; i++) {
		if (sg_list[i].length)
			return false;
	}
	return true;
}

static int tb_post_send(struct ibv_qp *ibqp, struct ibv_send_wr *wr,
			struct ibv_send_wr **bad_wr)
{
	struct tb_wq *sq = &to_tb_qp(ibqp)->sq;
	int ret = 0;

	pthread_spin_lock(&sq->lock);

	for (; wr; wr = wr->next) {
		if (wr->opcode != IBV_WR_SEND ||
		    (wr->send_flags & IBV_SEND_INLINE) ||
		    tb_sge_empty(wr->sg_list, wr->num_sge)) {
			ret = EINVAL;
		} else {
			ret = tb_wq_post(sq, wr->wr_id, wr->send_flags,
					 wr->sg_list, wr->num_sge);
		}
		if (ret) {
			*bad_wr = wr;
			break;
		}
	}

	pthread_spin_unlock(&sq->lock);
	return ret;
}

static int tb_post_recv(struct ibv_qp *ibqp, struct ibv_recv_wr *wr,
			struct ibv_recv_wr **bad_wr)
{
	struct tb_wq *rq = &to_tb_qp(ibqp)->rq;
	int ret = 0;

	pthread_spin_lock(&rq->lock);

	for (; wr; wr = wr->next) {
		ret = tb_wq_post(rq, wr->wr_id, 0, wr->sg_list, wr->num_sge);
		if (ret) {
			*bad_wr = wr;
			break;
		}
	}

	pthread_spin_unlock(&rq->lock);
	return ret;
}

static void tb_wr_start(struct ibv_qp_ex *ibqp)
{
	struct tb_wq *sq = &to_tb_qp_ex(ibqp)->sq;

	pthread_spin_lock(&sq->lock);
	sq->cur = sq->prod;
	sq->err = 0;
	sq->need_sge = false;
}

static void tb_wr_send(struct ibv_qp_ex *ibqp)
{
	struct tb_wq *sq = &to_tb_qp_ex(ibqp)->sq;
	struct tbrdma_wqe *wqe;
	int ret;

	if (sq->err)
		return;

	if (sq->need_sge || (ibqp->wr_flags & IBV_SEND_INLINE)) {
		sq->err = EINVAL;
		return;
	}

	ret = tb_wq_reserve(sq, sq->cur, &wqe);
	if (ret) {
		sq->err = ret;
		return;
	}

	wqe->wr_id = ibqp->wr_id;
	wqe->send_flags = ibqp->wr_flags;
	wqe->num_sge = 0;
	sq->cur++;
	sq->need_sge = true;
}

static void tb_wr_set_sge_list(struct ibv_qp_ex *ibqp, size_t num_sge,
			       const struct ibv_sge *sg_list)
{
	struct tb_wq *sq = &to_tb_qp_ex(ibqp)->sq;

	if (sq->err)
		return;

	if (!sq->need_sge || num_sge > sq->max_sge ||
	    tb_sge_empty(sg_list, num_sge)) {
		sq->err = EINVAL;
		return;
	}

	tb_wqe_set_sge(tb_wq_entry(sq, sq->cur - 1), sg_list, num_sge);
	sq->need_sge = false;
}

static void tb_wr_set_sge(struct ibv_qp_ex *ibqp, uint32_t lkey,
			  uint64_t addr, uint32_t length)
{
	struct ibv_sge sge = {
		.addr = addr,
		.length = length,
		.lkey = lkey,
	};

	tb_wr_set_sge_list(ibqp, 1, &sge);
}

static void tb_wr_set_inline_data(struct ibv_qp_ex *ibqp, void *addr,
				  size_t length)
{
	to_tb_qp_ex(ibqp)->sq.err = EINVAL;
}

static void tb_wr_set_inline_data_list(struct ibv_qp_ex *ibqp,
				       size_t num_buf,
				       const struct ibv_data_buf *buf_list)
{
	to_tb_qp_ex(ibqp)->sq.err = EINVAL;
}

static int tb_wr_complete(struct ibv_qp_ex *ibqp)
{
	struct tb_wq *sq = &to_tb_qp_ex(ibqp)->sq;
	int ret = sq->err;

	if (!ret && sq->need_sge)
		ret = EINVAL;

	/* Nothing of a failed batch is posted */
	if (!ret && sq->cur != sq->prod) {
		sq->prod = sq->cur;
		atomic_store_explicit((tb_atomic_t *)&sq->hdr->prod, sq->prod,
				      memory_order_release);
	}

	pthread_spin_unlock(&sq->lock);
	return ret;
}

static void tb_wr_abort(struct ibv_qp_ex *ibqp)
{
	pthread_spin_unlock(&to_tb_qp_ex(ibqp)->sq.lock);
}

static struct ibv_qp *tb_create_qp_ex(struct ibv_context *context,
				      struct ibv_qp_init_attr_ex *attr)
{
	struct tb_cmd_create_qp_ex_resp resp = {};
	struct tb_cmd_create_qp_ex cmd = {};
	struct ibv_qp_ex *qp_ex;
	struct tb_qp *qp;
	int ret;

	if ((attr->comp_mask & ~(IBV_QP_INIT_ATTR_PD |
				 IBV_QP_INIT_ATTR_SEND_OPS_FLAGS)) ||
	    ((attr->comp_mask & IBV_QP_INIT_ATTR_SEND_OPS_FLAGS) &&
	     (attr->send_ops_flags & ~IBV_QP_EX_WITH_SEND))) {
		errno = EOPNOTSUPP;
		return NULL;
	}
	if (!(attr->comp_mask & IBV_QP_INIT_ATTR_PD)) {
		errno = EINVAL;
		return NULL;
	}

	qp = calloc(1, sizeof(*qp));
	if (!qp) {
		errno = ENOMEM;
		return NULL;
	}

	tb_qp_init_cmd(to_tb_ctx(context), &cmd.drv_payload);

	ret = ibv_cmd_create_qp_ex2(context, &qp->vqp, attr, &cmd.ibv_cmd,
				    sizeof(cmd), &resp.ibv_resp, sizeof(resp),
				    NULL);
	if (ret) {
		errno = ret;
		goto err_free;
	}

	if (tb_qp_map(qp, context, &resp.drv_payload, &attr->cap))
		goto err_destroy;

	if (attr->comp_mask & IBV_QP_INIT_ATTR_SEND_OPS_FLAGS) {
		qp_ex = &qp->vqp.qp_ex;
		qp_ex->wr_start = tb_wr_start;
		qp_ex->wr_send = tb_wr_send;
		qp_ex->wr_set_sge = tb_wr_set_sge;
		qp_ex->wr_set_sge_list = tb_wr_set_sge_list;
		qp_ex->wr_set_inline_data = tb_wr_set_inline_data;
		qp_ex->wr_set_inline_data_list = tb_wr_set_inline_data_list;
		qp_ex->wr_complete = tb_wr_complete;
		qp_ex->wr_abort = tb_wr_abort;
		qp->vqp.comp_mask |= VERBS_QP_EX;
	}

	return &qp->vqp.qp;

err_destroy:
	ret = errno;
	ibv_cmd_destroy_qp(&qp->vqp.qp);
	errno = ret;
err_free:
	free(qp);
	return NULL;
}

static const struct verbs_context_ops tb_context_ops = {
	.query_device_ex = tb_query_device,
	.query_port = tb_query_port,
	.alloc_pd = tb_alloc_pd,
	.dealloc_pd = tb_free_pd,
	.reg_mr = tb_reg_mr,
	.reg_dmabuf_mr = tb_reg_dmabuf_mr,
	.dereg_mr = tb_dereg_mr,
	.create_cq = tb_create_cq,
	.create_cq_ex = tb_create_cq_ex,
	.destroy_cq = tb_destroy_cq,
	.poll_cq = tb_poll_cq,
	.req_notify_cq = ibv_cmd_req_notify_cq,
	.create_qp = tb_create_qp,
	.create_qp_ex = tb_create_qp_ex,
	.query_qp = tb_query_qp,
	.modify_qp = tb_modify_qp,
	.destroy_qp = tb_destroy_qp,
	.post_send = tb_post_send,
	.post_recv = tb_post_recv,
	.free_context = tb_free_context,
};

static void tb_parse_max_latency(struct tb_context *ctx)
{
	const char *env;
	int val;

	/*
	 * TBRDMA_MAX_LATENCY_US can be used to set the maximum
	 * tolerable latency. Smaller values give better latency but
	 * increase power consumption. If not set uses the kernel
	 * default.
	 */
	env = getenv("TBRDMA_MAX_LATENCY_US");
	if (!env)
		return;

	val = atoi(env);
	if (val < 0)
		return;

	ctx->has_max_latency = true;
	ctx->max_latency_us = val;
}

static struct verbs_context *tb_alloc_context(struct ibv_device *ibdev,
					      int cmd_fd, void *private_data)
{
	struct ib_uverbs_get_context_resp resp;
	struct ibv_get_context cmd;
	struct tb_context *ctx;

	ctx = verbs_init_and_alloc_context(ibdev, cmd_fd, ctx, base_ctx,
					   RDMA_DRIVER_THUNDERBOLT);
	if (!ctx)
		return NULL;

	if (ibv_cmd_get_context(&ctx->base_ctx, &cmd, sizeof(cmd), NULL,
				&resp, sizeof(resp), 0)) {
		verbs_uninit_context(&ctx->base_ctx);
		free(ctx);
		return NULL;
	}

	verbs_set_ops(&ctx->base_ctx, &tb_context_ops);
	tb_parse_max_latency(ctx);

	return &ctx->base_ctx;
}

static struct verbs_device *tb_device_alloc(struct verbs_sysfs_dev *unused)
{
	return calloc(1, sizeof(struct verbs_device));
}

static void tb_device_free(struct verbs_device *vdev)
{
	free(vdev);
}

static const struct verbs_match_ent tb_table[] = {
	VERBS_DRIVER_ID(RDMA_DRIVER_THUNDERBOLT),
	VERBS_NAME_MATCH("thunderbolt", NULL),
	{},
};

static const struct verbs_device_ops tb_dev_ops = {
	.name = "thunderbolt",
	.match_min_abi_version = TBRDMA_ABI_VERSION,
	.match_max_abi_version = TBRDMA_ABI_VERSION,
	.match_table = tb_table,
	.alloc_device = tb_device_alloc,
	.uninit_device = tb_device_free,
	.alloc_context = tb_alloc_context,
};
PROVIDER_DRIVER(thunderbolt, tb_dev_ops);
