/* -*- c++ -*- */
/*
 * Copyright 2026 btfz.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef INCLUDED_MIMO_MIMO_H_MATRIX_AGGREGATOR_IMPL_H
#define INCLUDED_MIMO_MIMO_H_MATRIX_AGGREGATOR_IMPL_H

#include <gnuradio/mimo/mimo_h_matrix_aggregator.h>

namespace gr {
namespace mimo {

class mimo_h_matrix_aggregator_impl : public mimo_h_matrix_aggregator
{
private:
    int d_fft_len;
    // 全局 H 矩阵缓存 (PMT 格式)
    pmt::pmt_t d_h11, d_h12, d_h21, d_h22;
    // 状态位：记录当前 H 是否是“新鲜”的
    bool d_h1_updated, d_h2_updated;

public:
    mimo_h_matrix_aggregator_impl(int fft_len);
    ~mimo_h_matrix_aggregator_impl();

    void forecast(int noutput_items, gr_vector_int& ninput_items_required) override;

    int general_work(int noutput_items,
                     gr_vector_int& ninput_items,
                     gr_vector_const_void_star& input_items,
                     gr_vector_void_star& output_items) override;
};

} // namespace mimo
} // namespace gr

#endif /* INCLUDED_MIMO_MIMO_H_MATRIX_AGGREGATOR_IMPL_H */
