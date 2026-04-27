/* -*- c++ -*- */
/*
 * Copyright 2026 btfz.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef INCLUDED_MIMO_MIMO_PRECISION_DECODER_H
#define INCLUDED_MIMO_MIMO_PRECISION_DECODER_H

#include <gnuradio/sync_block.h> // 修改为 sync_block
#include <gnuradio/mimo/api.h>

namespace gr {
namespace mimo {

/*!
 * \brief MIMO Precision Decoder with Regularized Zero-Forcing
 * \ingroup mimo
 */
class MIMO_API mimo_precision_decoder : virtual public gr::sync_block
{
public:
    typedef std::shared_ptr<mimo_precision_decoder> sptr;

    /*!
     * \brief Return a shared_ptr to a new instance of mimo::mimo_precision_decoder.
     * * 参数必须与 impl 构造函数一致，且建议带上默认值（需与 YAML 保持逻辑同步）
     */
    static sptr make(int fft_len = 64, 
                     int items_per_frame = 10, 
                     int path_id = 1, 
                     int max_cache = 2000, 
                     int delay_syms = 500, 
                     float alpha = 0.01);
};

} // namespace mimo
} // namespace gr

#endif /* INCLUDED_MIMO_MIMO_PRECISION_DECODER_H */
