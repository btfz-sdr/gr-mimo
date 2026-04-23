/* -*- c++ -*- */
/*
 * Copyright 2026 btfz.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "mimo_h_matrix_aggregator_impl.h"
#include <gnuradio/io_signature.h>
#include <pmt/pmt.h>

namespace gr {
namespace mimo {

mimo_h_matrix_aggregator::sptr mimo_h_matrix_aggregator::make(int fft_len)
{
    return gnuradio::make_block_sptr<mimo_h_matrix_aggregator_impl>(fft_len);
}

mimo_h_matrix_aggregator_impl::mimo_h_matrix_aggregator_impl(int fft_len)
    : gr::block("mimo_h_matrix_aggregator",
                gr::io_signature::make(2, 2, sizeof(gr_complex) * fft_len), // 2路输入
                gr::io_signature::make(2, 2, sizeof(gr_complex) * fft_len)), // 2路输出
      d_fft_len(fft_len)
{
    // 关键：初始化所有 PMT 变量为 NIL
    d_h11 = pmt::PMT_NIL;
    d_h12 = pmt::PMT_NIL;
    d_h21 = pmt::PMT_NIL;
    d_h22 = pmt::PMT_NIL;

    // 显式设置最小输出，防止 HPD 报错
    set_min_noutput_items(1);
}

mimo_h_matrix_aggregator_impl::~mimo_h_matrix_aggregator_impl() {}

void mimo_h_matrix_aggregator_impl::forecast(int noutput_items,
                                              gr_vector_int& ninput_items_required)
{
    // 告诉调度器，每一路最少只需要 1 个项就能尝试进入 general_work
    // 具体的消耗逻辑在 general_work 内部通过 std::min(noutput_items, ninput_items[port]) 处理
    ninput_items_required[0] = 1;
    ninput_items_required[1] = 1;
}
int mimo_h_matrix_aggregator_impl::general_work(int noutput_items,
                                                 gr_vector_int& ninput_items,
                                                 gr_vector_const_void_star& input_items,
                                                 gr_vector_void_star& output_items)
{
    // --- 处理端口 0 (RX1) ---
    int n0 = std::min(noutput_items, ninput_items[0]);
    if (n0 > 0) {
        memcpy(output_items[0], input_items[0], sizeof(gr_complex) * d_fft_len * n0);
        
        // 透传标签
        std::vector<gr::tag_t> tags;
        get_tags_in_range(tags, 0, nitems_read(0), nitems_read(0) + n0);
        for (const auto& tag : tags) {
            add_item_tag(0, tag.offset - nitems_read(0) + nitems_written(0), tag.key, tag.value);
        }
        
        consume(0, n0);
        produce(0, n0);
    }

    // --- 处理端口 1 (RX2) ---
    int n1 = std::min(noutput_items, ninput_items[1]);
    if (n1 > 0) {
        memcpy(output_items[1], input_items[1], sizeof(gr_complex) * d_fft_len * n1);
        
        // 透传标签
        std::vector<gr::tag_t> tags;
        get_tags_in_range(tags, 1, nitems_read(1), nitems_read(1) + n1);
        for (const auto& tag : tags) {
            add_item_tag(1, tag.offset - nitems_read(1) + nitems_written(1), tag.key, tag.value);
        }
        
        consume(1, n1);
        produce(1, n1);
    }

    // 核心：返回 0，告诉调度器我们通过 produce 告知了进度
    // 即使一路没有数据，只要另一路处理了，流图就不会停
    return 0; 
}

} // namespace mimo
} // namespace gr
