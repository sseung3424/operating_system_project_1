#include "projects/automated_warehouse/aw_message.h"

void send_message(struct message_box* m_box, struct message* msg) {
    if(m_box->dirtyBit == 0) {
        m_box->msg = *msg;
        m_box->dirtyBit = 1;
    }
}

struct message receive_message(struct message_box* m_box) {
    struct message msg;
    if(m_box->dirtyBit == 1) {
        msg = m_box->msg;
        m_box->dirtyBit = 0;
    }
    else {
    msg.row = MSG_INVALID;  
    msg.col = MSG_INVALID;  
    }
    return msg;
}