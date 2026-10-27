#include "tracking_ipc.h"
#include <mqueue.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>

struct ipc_queue_t {
    mqd_t mq;
};

ipc_queue_t* ipc_queue_create(size_t item_size, size_t max_items) {
    ipc_queue_t* q = (ipc_queue_t*)malloc(sizeof(ipc_queue_t));
    if (!q) return NULL;

    struct mq_attr attr;
    attr.mq_flags = 0;
    attr.mq_maxmsg = max_items;
    attr.mq_msgsize = item_size;
    attr.mq_curmsgs = 0;

    q->mq = mq_open("/l1if_cmd_queue", O_CREAT | O_RDWR | O_NONBLOCK, 0666, &attr);
    if (q->mq == (mqd_t)-1) {
        perror("[-] Failed to open OSAL command queue");
        free(q);
        return NULL;
    }
    return q;
}

IpcStatus ipc_queue_send(ipc_queue_t *q, const void *msg, uint32_t timeout_ms) {
    (void)timeout_ms;
    if (mq_send(q->mq, (const char*)msg, sizeof(struct ChannelControlCommand), 0) == 0) {
        return IPC_OK;
    }
    return (errno == EAGAIN) ? IPC_TIMEOUT : IPC_ERROR;
}

IpcStatus ipc_queue_recv(ipc_queue_t *q, void *msg, uint32_t timeout_ms) {
    (void)timeout_ms;
    struct mq_attr attr;
    if (mq_getattr(q->mq, &attr) < 0) return IPC_ERROR;

    size_t buf_size = (attr.mq_msgsize > (long)sizeof(struct ChannelControlCommand)) 
                      ? attr.mq_msgsize : sizeof(struct ChannelControlCommand);
    char temp_buf[buf_size];

    ssize_t bytes_read = mq_receive(q->mq, temp_buf, buf_size, NULL);
    if (bytes_read >= (ssize_t)sizeof(struct ChannelControlCommand)) {
        memcpy(msg, temp_buf, sizeof(struct ChannelControlCommand));
        return IPC_OK;
    }
    return (errno == EAGAIN) ? IPC_TIMEOUT : IPC_ERROR;
}

void ipc_queue_destroy(ipc_queue_t *q) {
    if (q) {
        mq_close(q->mq);
        free(q);
    }
}