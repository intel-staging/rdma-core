---
layout: page
title: THUNDERBOLT
section: 7
tagline: Verbs
date: 2026-11-07
header: "Thunderbolt RDMA Provider Manual"
footer: thunderbolt
---

# NAME

thunderbolt \- Software RDMA over Thunderbolt/USB4

# DESCRIPTION

The thunderbolt_rdma kernel driver implements RDMA between two hosts
connected with a Thunderbolt/USB4 cable, following the USB4 RDMA
Inter-Domain Service specification. One RDMA device is created for each
connected host.

Only Unreliable Connection (UC) queue pairs with SEND and RECV are
supported, with a path MTU of 4096.

The QPN and GID of each side are exchanged out of band, for example over
thunderbolt-net.

# ENVIRONMENT

TBRDMA_MAX_LATENCY_US
:	Caps how long the poll thread may sleep while the queue pairs of the
	device are idle. Unset gives the kernel default (up to 10 ms), 0 keeps
	the thread polling all the time. Values below 50 need CAP_SYS_NICE.

# NOTES

A message takes one 4 KiB frame of the send queue per started 4 KiB, and
the send queue holds at least 256 frames. Messages larger than 1 MiB
therefore need a send queue depth of at least the message size divided by
4 KiB. The reported max_msg_sz is the limit at the maximum depth of 4095.

# SEE ALSO

**rdma**(8), **ibv_create_qp**(3), **ibv_req_notify_cq**(3)
