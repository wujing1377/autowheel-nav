#include <iostream>
#include <string.h>
#include "yesense_decoder_comm.h"
#include "yesense_decoder.h"

namespace yesense {

yesense_decoder::yesense_decoder()
{
    memset(decode_data, 0, DATA_BUF_SIZE);
    decode_buf_len = 0u;
    std_out_decoder = new yis_std_out_decoder();
    cmd_info.flg = 0u;
    cmd_info.result = 0x00u;
    cmd_info.data_class = 0x00u;
}

yesense_decoder::~yesense_decoder()
{
    delete std_out_decoder;
}

int yesense_decoder::data_proc(unsigned char *data, unsigned int len, yis_out_data_t *result)
{
    if((len && NULL == data) || NULL == result)
    {
        return para_err;
    }
    if(len > DATA_BUF_SIZE - decode_buf_len)
    {
        decode_buf_len = 0u;
        return buf_full;
    }
    if(len)
    {
        memcpy(decode_data + decode_buf_len, data, len);
        decode_buf_len += len;
    }
    if(!decode_buf_len)
    {
        return no_header;
    }

    int ret = std_out_decoder->data_proc(decode_data, decode_buf_len, result);
    msg_idx_t *msg_idx = std_out_decoder->msg_idx_obt();
    if(no_header == ret)
    {
        unsigned int keep = decode_data[decode_buf_len - 1u] == 0x59u ? 1u : 0u;
        if(decode_buf_len > keep)
        {
            clear_buf_data(0u, decode_buf_len - keep - 1u);
        }
    }
    else if(analysis_ok == ret)
    {
        clear_buf_data(0u, msg_idx->end_idx);
    }
    else if(crc_err == ret || para_err == ret)
    {
        clear_buf_data(0u, msg_idx->st_idx);
    }
    return ret;
}

int yesense_decoder::clear_buf_data(unsigned int st_idx, unsigned int end_idx)
{
    if(st_idx > end_idx || end_idx >= decode_buf_len)
    {
        return para_err;
    }
    unsigned int cnt = end_idx - st_idx + 1u;
    memmove(decode_data + st_idx, decode_data + end_idx + 1u, decode_buf_len - end_idx - 1u);
    decode_buf_len -= cnt;
    return analysis_ok;
}

}
