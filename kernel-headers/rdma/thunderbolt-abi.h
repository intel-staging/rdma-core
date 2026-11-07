/* SPDX-License-Identifier: (GPL-2.0 WITH Linux-syscall-note) OR BSD-3-Clause */
/*
 * RDMA over Thunderbolt/USB4
 *
 * Copyright (C) 2026, Intel Corporation
 */

#ifndef _THUNDERBOLT_USER_H
#define _THUNDERBOLT_USER_H

#include <linux/types.h>

#define TBRDMA_ABI_VERSION		1

/*
 * The send queue, receive queue and completion queue are rings in
 * memory shared with the kernel. They start with this struct followed
 * by the entries itself. Number of entries is always power of 2.
 *
 * Fields prod and cons are free running indices. Userspace produces
 * send and receive queue entries and the kernel completion queue
 * entries. Indices are padded so that they are in separate cache lines
 * for performance reasons.
 */
struct tbrdma_queue {
	__u32 prod;
	__u32 pad0[31];
	__u32 cons;
	__u32 pad1[31];
};

struct tbrdma_sge {
	__aligned_u64 addr;
	__u32 length;
	__u32 lkey;
};

/*
 * Each entry is followed by max_send_sge or max_recv_sge SGEs, so it takes
 * 1 + max_sge slots of this size. send_flags takes IB_SEND_* values like the
 * post_send command does.
 */
struct tbrdma_wqe {
	__aligned_u64 wr_id;
	__u32 send_flags;
	__u32 num_sge;
	struct tbrdma_sge sge[];
};

struct tbrdma_cqe {
	__aligned_u64 wr_id;
	__u32 status;
	__u32 opcode;
	__u32 byte_len;
	__u32 qp_num;
	__u32 reserved[2];
};

/*
 * At the moment comp_mask should be set to zero. It is reserved for
 * future expansion.
 */
struct tbrdma_create_cq {
	__aligned_u64 comp_mask;
};

struct tbrdma_create_cq_resp {
	__aligned_u64 offset;
	__u32 size;
	__u32 entries;
	__aligned_u64 comp_mask;
};

#define TBRDMA_CREATE_QP_MAX_LATENCY	(1 << 0)

struct tbrdma_create_qp {
	__aligned_u64 comp_mask;
	__u32 max_latency_us;	/* valid with TBRDMA_CREATE_QP_MAX_LATENCY */
	__u32 reserved;
};

struct tbrdma_create_qp_resp {
	__aligned_u64 offset;
	__u32 size;
	__u32 sq_entries;
	__u32 rq_offset;
	__u32 rq_entries;
	__aligned_u64 comp_mask;
};

#endif /* _THUNDERBOLT_USER_H */
