#define _GNU_SOURCE
#include "sdr3_orin_ring.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

uint64_t orin_monotonic_raw_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

int orin_open_udp_rx_socket(const char *bind_ip, uint16_t port, int rcvbuf_bytes, int timeout_ms) {
    int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0) {
        return -1;
    }

    int one = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    if (rcvbuf_bytes > 0) {
        (void)setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf_bytes, sizeof(rcvbuf_bytes));
    }

    if (timeout_ms > 0) {
        struct timeval tv;
        tv.tv_sec  = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000;
        (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    }

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    if (bind_ip == NULL || bind_ip[0] == '\0' || strcmp(bind_ip, "0.0.0.0") == 0) {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (inet_pton(AF_INET, bind_ip, &addr.sin_addr) != 1) {
        close(fd);
        errno = EINVAL;
        return -1;
    }

    if (bind(fd, (const struct sockaddr *)&addr, sizeof(addr)) != 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static int find_or_alloc_node(orin_rx_tracker_t *tr, uint32_t ip_be, uint16_t port_be) {
    const bool is_loopback = (ip_be == htonl(INADDR_LOOPBACK));
    for (uint32_t k = 0; k < tr->num_active_nodes; k++) {
        if (!tr->nodes[k].active || tr->nodes[k].src_ipv4_be != ip_be) {
            continue;
        }
        if (!is_loopback && tr->nodes[k].src_port_be != port_be) {
            /* Streamer restarted on this physical board with a new ephemeral UDP port */
            tr->nodes[k].src_port_be = port_be;
            tr->nodes[k].seq_init    = false;
            return (int)k;
        }
        if (tr->nodes[k].src_port_be == port_be) {
            return (int)k;
        }
    }
    if (tr->num_active_nodes >= SDR3_MAX_NODES) {
        return -1;
    }
    uint32_t nid = tr->num_active_nodes++;
    memset(&tr->nodes[nid], 0, sizeof(tr->nodes[nid]));
    tr->nodes[nid].src_ipv4_be = ip_be;
    tr->nodes[nid].src_port_be = port_be;
    tr->nodes[nid].active      = true;
    return (int)nid;
}

int orin_ingest_batch_multi(int rx_fd, int wake_efd, orin_zero_copy_ring_t *ring,
                            orin_rx_tracker_t *tracker) {
    struct mmsghdr     msgs[SDR3_BATCH_PKTS];
    struct iovec       iovs[SDR3_BATCH_PKTS];
    struct sockaddr_in src_addrs[SDR3_BATCH_PKTS];
    struct sockaddr_in drop_src;
    sdr3_udp_frame_t   drop_scratch;

    /* Reserve 2 guard slots between producer and GPU consumer */
    const uint64_t usable_slots = SDR3_RING_SLOTS - 2ULL;
    uint64_t base_wr = __atomic_load_n(&ring->wr_idx, __ATOMIC_RELAXED);
    uint64_t cur_rd  = __atomic_load_n(&ring->rd_idx, __ATOMIC_ACQUIRE);
    uint64_t used    = (base_wr >= cur_rd) ? (base_wr - cur_rd) : 0ULL;
    uint64_t free_sl = (used < usable_slots) ? (usable_slots - used) : 0ULL;

    size_t req_pkts = SDR3_BATCH_PKTS;
    bool   dropping = false;
    if (free_sl == 0ULL) {
        req_pkts = 1U;
        dropping = true;
    } else if (free_sl < req_pkts) {
        req_pkts = (size_t)free_sl;
    }

    memset(msgs, 0, sizeof(msgs));
    memset(src_addrs, 0, sizeof(src_addrs));
    memset(&drop_src, 0, sizeof(drop_src));
    for (size_t i = 0; i < req_pkts; i++) {
        sdr3_udp_frame_t *dst = dropping ? &drop_scratch
                                         : &ring->slots[(base_wr + i) % SDR3_RING_SLOTS].pkt;
        iovs[i].iov_base            = dst;
        iovs[i].iov_len             = sizeof(*dst);
        msgs[i].msg_hdr.msg_iov     = &iovs[i];
        msgs[i].msg_hdr.msg_iovlen  = 1U;
        msgs[i].msg_hdr.msg_name    = dropping ? (void *)&drop_src : (void *)&src_addrs[i];
        msgs[i].msg_hdr.msg_namelen = sizeof(struct sockaddr_in);
    }

    int n = recvmmsg(rx_fd, msgs, (unsigned int)req_pkts, MSG_WAITFORONE, NULL);
    if (n < 0) {
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
            return 0;
        }
        return -1;
    }

    if (dropping) {
        for (int i = 0; i < n; i++) {
            bool trunc = (msgs[i].msg_hdr.msg_flags & MSG_TRUNC) != 0;
            if (trunc || msgs[i].msg_len != SDR3_FRAME_BYTES || drop_scratch.magic != SDR3_MAGIC) {
                ring->bad_frames++;
                continue;
            }
            int nid = find_or_alloc_node(tracker, drop_src.sin_addr.s_addr, drop_src.sin_port);
            if (nid < 0) {
                ring->bad_frames++;
                continue;
            }
            orin_node_state_t *st = &tracker->nodes[nid];
            if (st->seq_init && drop_scratch.seq_id != st->exp_seq) {
                uint16_t gap = (uint16_t)(drop_scratch.seq_id - st->exp_seq);
                if (gap < 0x8000U) {
                    st->lost_pkts     += gap;
                    ring->lost_frames += gap;
                }
            }
            if (!st->seq_init || (uint16_t)(drop_scratch.seq_id - st->exp_seq) < 0x8000U) {
                st->seq_init = true;
                st->exp_seq  = (uint16_t)(drop_scratch.seq_id + 1U);
            }
            ring->ring_overruns++;
        }
        return 0;
    }

    uint64_t now_ns    = orin_monotonic_raw_ns();
    uint64_t valid_cnt = 0;

    for (int i = 0; i < n; i++) {
        sdr3_udp_frame_t *rx = &ring->slots[(base_wr + (uint64_t)i) % SDR3_RING_SLOTS].pkt;
        bool trunc = (msgs[i].msg_hdr.msg_flags & MSG_TRUNC) != 0;
        if (trunc || msgs[i].msg_len != SDR3_FRAME_BYTES || rx->magic != SDR3_MAGIC) {
            ring->bad_frames++;
            continue;
        }
        int nid = find_or_alloc_node(tracker, src_addrs[i].sin_addr.s_addr, src_addrs[i].sin_port);
        if (nid < 0) {
            ring->bad_frames++;
            continue;
        }
        orin_node_state_t *st = &tracker->nodes[nid];
        if (st->seq_init && rx->seq_id != st->exp_seq) {
            uint16_t gap = (uint16_t)(rx->seq_id - st->exp_seq);
            if (gap >= 0x8000U) {
                /* Out-of-order late/duplicate frame: skip so Welch 50% overlap stays monotonic */
                continue;
            }
            st->lost_pkts     += gap;
            ring->lost_frames += gap;
            st->exp_seq        = (uint16_t)(rx->seq_id + 1U);
        } else {
            st->seq_init = true;
            st->exp_seq  = (uint16_t)(rx->seq_id + 1U);
        }
        st->rx_pkts++;
        if (rx->wake_mask != 0U) {
            ring->wake_events++;
        }

        uint64_t dst_idx = (base_wr + valid_cnt) % SDR3_RING_SLOTS;
        if ((uint64_t)i != valid_cnt) {
            ring->slots[dst_idx].pkt = *rx;
        }
        ring->slots[dst_idx].src_ipv4_be = src_addrs[i].sin_addr.s_addr;
        ring->slots[dst_idx].src_port_be = src_addrs[i].sin_port;
        ring->slots[dst_idx].node_id     = (uint8_t)nid;
        ring->slots[dst_idx].reserved0   = 0U;
        ring->rx_mono_ns[dst_idx]        = now_ns;
        ring->rx_valid_pkts++;
        valid_cnt++;
    }

    if (valid_cnt > 0U) {
        __atomic_store_n(&ring->wr_idx, base_wr + valid_cnt, __ATOMIC_RELEASE);
        if (wake_efd >= 0) {
            uint64_t inc = 1ULL;
            ssize_t  wr  = write(wake_efd, &inc, sizeof(inc));
            (void)wr;
        }
    }
    return (int)valid_cnt;
}

int orin_ingest_batch(int rx_fd, int wake_efd, orin_zero_copy_ring_t *ring,
                      uint16_t *exp_seq, bool *seq_init) {
    /* Legacy single-sender wrapper */
    struct mmsghdr   msgs[SDR3_BATCH_PKTS];
    struct iovec     iovs[SDR3_BATCH_PKTS];
    sdr3_udp_frame_t drop_scratch;

    const uint64_t usable_slots = SDR3_RING_SLOTS - 2ULL;
    uint64_t base_wr = __atomic_load_n(&ring->wr_idx, __ATOMIC_RELAXED);
    uint64_t cur_rd  = __atomic_load_n(&ring->rd_idx, __ATOMIC_ACQUIRE);
    uint64_t used    = (base_wr >= cur_rd) ? (base_wr - cur_rd) : 0ULL;
    uint64_t free_sl = (used < usable_slots) ? (usable_slots - used) : 0ULL;

    size_t req_pkts = SDR3_BATCH_PKTS;
    bool   dropping = false;
    if (free_sl == 0ULL) {
        req_pkts = 1U;
        dropping = true;
    } else if (free_sl < req_pkts) {
        req_pkts = (size_t)free_sl;
    }

    memset(msgs, 0, sizeof(msgs));
    for (size_t i = 0; i < req_pkts; i++) {
        sdr3_udp_frame_t *dst = dropping ? &drop_scratch
                                         : &ring->slots[(base_wr + i) % SDR3_RING_SLOTS].pkt;
        iovs[i].iov_base           = dst;
        iovs[i].iov_len            = sizeof(*dst);
        msgs[i].msg_hdr.msg_iov    = &iovs[i];
        msgs[i].msg_hdr.msg_iovlen = 1U;
    }

    int n = recvmmsg(rx_fd, msgs, (unsigned int)req_pkts, MSG_WAITFORONE, NULL);
    if (n < 0) {
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
            return 0;
        }
        return -1;
    }

    if (dropping) {
        for (int i = 0; i < n; i++) {
            bool trunc = (msgs[i].msg_hdr.msg_flags & MSG_TRUNC) != 0;
            if (trunc || msgs[i].msg_len != SDR3_FRAME_BYTES || drop_scratch.magic != SDR3_MAGIC) {
                ring->bad_frames++;
                continue;
            }
            if (*seq_init && drop_scratch.seq_id != *exp_seq) {
                uint16_t gap = (uint16_t)(drop_scratch.seq_id - *exp_seq);
                if (gap < 0x8000U) {
                    ring->lost_frames += gap;
                }
            }
            if (!(*seq_init) || (uint16_t)(drop_scratch.seq_id - *exp_seq) < 0x8000U) {
                *seq_init = true;
                *exp_seq  = (uint16_t)(drop_scratch.seq_id + 1U);
            }
            ring->ring_overruns++;
        }
        return 0;
    }

    uint64_t now_ns    = orin_monotonic_raw_ns();
    uint64_t valid_cnt = 0;

    for (int i = 0; i < n; i++) {
        sdr3_udp_frame_t *rx = &ring->slots[(base_wr + (uint64_t)i) % SDR3_RING_SLOTS].pkt;
        bool trunc = (msgs[i].msg_hdr.msg_flags & MSG_TRUNC) != 0;
        if (trunc || msgs[i].msg_len != SDR3_FRAME_BYTES || rx->magic != SDR3_MAGIC) {
            ring->bad_frames++;
            continue;
        }
        if (*seq_init && rx->seq_id != *exp_seq) {
            uint16_t gap = (uint16_t)(rx->seq_id - *exp_seq);
            if (gap >= 0x8000U) {
                continue;
            }
            ring->lost_frames += gap;
            *exp_seq = (uint16_t)(rx->seq_id + 1U);
        } else {
            *seq_init = true;
            *exp_seq  = (uint16_t)(rx->seq_id + 1U);
        }
        if (rx->wake_mask != 0U) {
            ring->wake_events++;
        }

        uint64_t dst_slot = (base_wr + valid_cnt) % SDR3_RING_SLOTS;
        if ((uint64_t)i != valid_cnt) {
            ring->slots[dst_slot].pkt = *rx;
        }
        ring->slots[dst_slot].node_id = 0U;
        ring->rx_mono_ns[dst_slot]    = now_ns;
        ring->rx_valid_pkts++;
        valid_cnt++;
    }

    if (valid_cnt > 0U) {
        __atomic_store_n(&ring->wr_idx, base_wr + valid_cnt, __ATOMIC_RELEASE);
        if (wake_efd >= 0) {
            uint64_t inc = 1ULL;
            ssize_t  wr  = write(wake_efd, &inc, sizeof(inc));
            (void)wr;
        }
    }
    return (int)valid_cnt;
}

int orin_gpio_hit_open_file(orin_gpio_sink_t *sink, const char *sysfs_or_sim_path) {
    sink->fd            = -1;
    sink->is_chardev_v2 = false;
    if (sysfs_or_sim_path == NULL || sysfs_or_sim_path[0] == '\0') {
        return 0;
    }
    sink->fd = open(sysfs_or_sim_path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    return (sink->fd >= 0) ? 0 : -1;
}

int orin_gpio_hit_open_chardev(orin_gpio_sink_t *sink, const char *gpiochip_path, uint32_t line_offset) {
    sink->fd            = -1;
    sink->is_chardev_v2 = false;
    int chip_fd = open(gpiochip_path, O_RDONLY | O_CLOEXEC);
    if (chip_fd < 0) {
        return -1;
    }

    struct gpio_v2_line_request req;
    memset(&req, 0, sizeof(req));
    req.offsets[0]          = line_offset;
    req.num_lines           = 1U;
    req.config.flags        = GPIO_V2_LINE_FLAG_OUTPUT;
    req.config.num_attrs    = 1U;
    req.config.attrs[0].attr.id     = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
    req.config.attrs[0].attr.values = 0ULL;
    req.config.attrs[0].mask        = 1ULL;
    snprintf(req.consumer, sizeof(req.consumer), "orin-cfar-hit");

    int rc = ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req);
    close(chip_fd);
    if (rc < 0 || req.fd < 0) {
        return -1;
    }
    sink->fd            = req.fd;
    sink->is_chardev_v2 = true;
    return 0;
}

int orin_gpio_hit_pulse(const orin_gpio_sink_t *sink, uint64_t timestamp_ns, uint32_t hit_count) {
    (void)timestamp_ns;
    (void)hit_count;
    if (sink == NULL || sink->fd < 0) {
        return 0;
    }
    if (sink->is_chardev_v2) {
        struct gpio_v2_line_values vals = {.bits = 1ULL, .mask = 1ULL};
        if (ioctl(sink->fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &vals) < 0) {
            return -1;
        }
        vals.bits = 0ULL;
        if (ioctl(sink->fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &vals) < 0) {
            return -1;
        }
        return 0;
    }
    if (pwrite(sink->fd, "1", 1U, 0) < 0) {
        return -1;
    }
    if (pwrite(sink->fd, "0", 1U, 0) < 0) {
        return -1;
    }
    return 0;
}

void orin_gpio_hit_close(orin_gpio_sink_t *sink) {
    if (sink != NULL && sink->fd >= 0) {
        close(sink->fd);
        sink->fd            = -1;
        sink->is_chardev_v2 = false;
    }
}
