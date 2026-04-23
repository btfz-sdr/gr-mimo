/* -*- c++ -*- */
/*
 * Copyright 2026 btfz.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "ofdm_chanest_vcvc_impl.h"
#include <gnuradio/io_signature.h>

namespace gr {
namespace mimo {

ofdm_chanest_vcvc::sptr
ofdm_chanest_vcvc::make(const std::vector<gr_complex>& sync_symbol1,
                        const std::vector<gr_complex>& sync_symbol2,
                        const std::vector<gr_complex>& sync_symbol3,
                        int n_data_symbols,
                        int eq_noise_red_len,
                        int max_carr_offset,
                        bool force_one_sync_symbol)
{
    return gnuradio::make_block_sptr<ofdm_chanest_vcvc_impl>(sync_symbol1,
                                                             sync_symbol2,
                                                             sync_symbol3,
                                                             n_data_symbols,
                                                             eq_noise_red_len,
                                                             max_carr_offset,
                                                             force_one_sync_symbol);
}

ofdm_chanest_vcvc_impl::ofdm_chanest_vcvc_impl(
    const std::vector<gr_complex>& sync_symbol1,
    const std::vector<gr_complex>& sync_symbol2,
    const std::vector<gr_complex>& sync_symbol3,
    int n_data_symbols,
    int eq_noise_red_len,
    int max_carr_offset,
    bool force_one_sync_symbol)
    : block("ofdm_chanest_vcvc",
            io_signature::make(1, 1, sizeof(gr_complex) * sync_symbol1.size()),
            io_signature::make(1, 2, sizeof(gr_complex) * sync_symbol1.size())),
      d_fft_len(sync_symbol1.size()),
      d_n_data_syms(n_data_symbols),
      d_n_sync_syms(1),  // 保持原有的逻辑，只用于信道估计
      d_eq_noise_red_len(eq_noise_red_len),
      d_ref_sym((!sync_symbol2.empty() && !force_one_sync_symbol) ? sync_symbol2
                                                                  : sync_symbol1),
      d_corr_v(sync_symbol2),
      d_known_symbol_diffs(0, 0),
      d_new_symbol_diffs(0, 0),
      d_first_active_carrier(0),
      d_last_active_carrier(sync_symbol2.size() - 1),
      d_interpolate(false),
      d_sync_symbol3(sync_symbol3),
      d_n_sync_syms_actual(3)  // 实际的同步符号数量
{
    // ofdm_chanest_vcvc_impl.cc 构造函数中增加：
    message_port_register_in(pmt::mp("h_in"));
    message_port_register_out(pmt::mp("h_out"));
    set_msg_handler(pmt::mp("h_in"),
        [this](const pmt::pmt_t& msg) { this->handle_h_msg(msg); });

    // 初始化变量
    d_remote_h1x = pmt::PMT_NIL;
    d_remote_h2x = pmt::PMT_NIL;

    // Set index of first and last active carrier
    for (int i = 0; i < d_fft_len; i++) {
        if (d_ref_sym[i] != gr_complex(0, 0)) {
            d_first_active_carrier = i;
            break;
        }
    }
    for (int i = d_fft_len - 1; i >= 0; i--) {
        if (d_ref_sym[i] != gr_complex(0, 0)) {
            d_last_active_carrier = i;
            break;
        }
    }

    // Sanity checks
    if (!sync_symbol2.empty() && !sync_symbol3.empty()) {
        if (sync_symbol1.size() != sync_symbol2.size() || 
            sync_symbol1.size() != sync_symbol3.size()) {
            throw std::invalid_argument("sync symbols must have equal length.");
        }
        if (!force_one_sync_symbol) {
            d_n_sync_syms = 2;  // 保持原有逻辑，使用sync1和sync2进行估计
        }
    } else {
        if (sync_symbol1[d_first_active_carrier + 1] == gr_complex(0, 0)) {
            d_last_active_carrier++;
            d_interpolate = true;
        }
    }

    // Set up coarse freq estimation info
    // Allow all possible values:
    d_max_neg_carr_offset = -d_first_active_carrier;
    d_max_pos_carr_offset = d_fft_len - d_last_active_carrier - 1;
    if (max_carr_offset != -1) {
        d_max_neg_carr_offset = std::max(-max_carr_offset, d_max_neg_carr_offset);
        d_max_pos_carr_offset = std::min(max_carr_offset, d_max_pos_carr_offset);
    }
    // Carrier offsets must be even
    if (d_max_neg_carr_offset % 2)
        d_max_neg_carr_offset++;
    if (d_max_pos_carr_offset % 2)
        d_max_pos_carr_offset--;

    if (d_n_sync_syms == 2) {
        for (int i = 0; i < d_fft_len; i++) {
            if (sync_symbol1[i] == gr_complex(0, 0)) {
                d_corr_v[i] = gr_complex(0, 0);
            } else {
                d_corr_v[i] /= sync_symbol1[i];
            }
        }
    } else {
        d_corr_v.resize(0, 0);
        d_known_symbol_diffs.resize(d_fft_len, 0);
        d_new_symbol_diffs.resize(d_fft_len, 0);
        for (int i = d_first_active_carrier;
             i < d_last_active_carrier - 2 && i < d_fft_len - 2;
             i += 2) {
            d_known_symbol_diffs[i] = std::norm(sync_symbol1[i] - sync_symbol1[i + 2]);
        }
    }

    set_output_multiple(d_n_data_syms);
    set_relative_rate((uint64_t)d_n_data_syms, (uint64_t)(d_n_data_syms + d_n_sync_syms_actual));  // 使用实际同步符号数
    set_tag_propagation_policy(TPP_DONT);
}

ofdm_chanest_vcvc_impl::~ofdm_chanest_vcvc_impl() {}

void ofdm_chanest_vcvc_impl::handle_h_msg(pmt::pmt_t msg)
{
    // 我们约定消息是一个 dict，包含 h1x 和 h2x
    if (pmt::is_dict(msg)) {
        d_remote_h1x = pmt::dict_ref(msg, pmt::mp("h1x"), pmt::PMT_NIL);
        d_remote_h2x = pmt::dict_ref(msg, pmt::mp("h2x"), pmt::PMT_NIL);
    }
}

void ofdm_chanest_vcvc_impl::forecast(int noutput_items,
                                      gr_vector_int& ninput_items_required)
{
    ninput_items_required[0] =
        (noutput_items / d_n_data_syms) * (d_n_data_syms + d_n_sync_syms_actual);  // 使用实际同步符号数
}

int ofdm_chanest_vcvc_impl::get_carr_offset(const gr_complex* sync_sym1,
                                            const gr_complex* sync_sym2)
{
    int carr_offset = 0;
    if (!d_corr_v.empty()) {
        // Use Schmidl & Cox method
        float Bg_max = 0;
        // g here is 2g in the paper
        for (int g = d_max_neg_carr_offset; g <= d_max_pos_carr_offset; g += 2) {
            gr_complex tmp = gr_complex(0, 0);
            for (int k = 0; k < d_fft_len; k++) {
                if (d_corr_v[k] != gr_complex(0, 0)) {
                    tmp += std::conj(sync_sym1[k + g]) * std::conj(d_corr_v[k]) *
                           sync_sym2[k + g];
                }
            }
            if (std::abs(tmp) > Bg_max) {
                Bg_max = std::abs(tmp);
                carr_offset = g;
            }
        }
    } else {
        // Correlate
        std::fill(d_new_symbol_diffs.begin(), d_new_symbol_diffs.end(), 0);
        for (int i = 0; i < d_fft_len - 2; i++) {
            d_new_symbol_diffs[i] = std::norm(sync_sym1[i] - sync_sym1[i + 2]);
        }

        float sum;
        float max = 0;
        for (int g = d_max_neg_carr_offset; g <= d_max_pos_carr_offset; g += 2) {
            sum = 0;
            for (int j = 0; j < d_fft_len; j++) {
                if (d_known_symbol_diffs[j]) {
                    sum += (d_known_symbol_diffs[j] * d_new_symbol_diffs[j + g]);
                }
                if (sum > max) {
                    max = sum;
                    carr_offset = g;
                }
            }
        }
    }
    return carr_offset;
}


// 修改后的 get_chan_taps：彻底去掉对类成员变量的依赖，全部由参数决定
void ofdm_chanest_vcvc_impl::get_chan_taps(const gr_complex* rx_sym,        // 当前要处理的符号起始指针
                                           const std::vector<gr_complex>& ref_sym, // 对应的参考信号
                                           int carr_offset,
                                           std::vector<gr_complex>& taps)
{
    // 强制重置 taps 容器，确保没有旧数据
    std::fill(taps.begin(), taps.end(), gr_complex(0, 0));
    
    int loop_start = 0;
    int loop_end = d_fft_len;
    if (carr_offset > 0) {
        loop_start = carr_offset;
    } else if (carr_offset < 0) {
        loop_end = d_fft_len + carr_offset;
    }

    // 核心计算：使用传入的 rx_sym 和 ref_sym
    for (int i = loop_start; i < loop_end; i++) {
        if (ref_sym[i - carr_offset] != gr_complex(0, 0)) {
            taps[i - carr_offset] = rx_sym[i] / ref_sym[i - carr_offset];
        }
    }

    // 插值逻辑也改为只操作传入的 taps 容器
    if (d_interpolate) {
        for (int i = d_first_active_carrier + 1; i < d_last_active_carrier; i += 2) {
            taps[i] = taps[i - 1];
        }
        taps[d_last_active_carrier] = taps[d_last_active_carrier - 1];
    }

    if (d_eq_noise_red_len) {
        // TODO
        // 1) IFFT
        // 2) Set all elements > d_eq_noise_red_len to zero
        // 3) FFT
    }
}


// Operates on a per-frame basis
int ofdm_chanest_vcvc_impl::general_work(int noutput_items,
                                         gr_vector_int& ninput_items,
                                         gr_vector_const_void_star& input_items,
                                         gr_vector_void_star& output_items)
{
    const gr_complex* in = (const gr_complex*)input_items[0];
    gr_complex* out = (gr_complex*)output_items[0];
    const int framesize = d_n_sync_syms_actual + d_n_data_syms;  // 使用实际同步符号数

    // 1. 频率估计 (基于 sync1 和 sync2)
    int carr_offset = get_carr_offset(in, in + d_fft_len); 

    // 2. 显式定义独立的容器，确保数值隔离和标签一致性
    std::vector<gr_complex> h1x_taps(d_fft_len, 0);
    std::vector<gr_complex> h2x_taps(d_fft_len, 0);

    // 3. 计算 H1x: 传入 T2 符号指针 (in + d_fft_len) 和 TX1 的参考信号
    get_chan_taps(in + d_fft_len, d_ref_sym, carr_offset, h1x_taps);

    // 4. 计算 H2x: 传入 T3 符号指针 (in + 2 * d_fft_len) 和 TX2 的参考信号
    get_chan_taps(in + 2 * d_fft_len, d_sync_symbol3, carr_offset, h2x_taps);

    // 5. 序列化当前块计算出的 Taps (本地分量)
    pmt::pmt_t pmt_h1x_local = pmt::init_c32vector(d_fft_len, h1x_taps);
    pmt::pmt_t pmt_h2x_local = pmt::init_c32vector(d_fft_len, h2x_taps);

    // 【新增】发射消息给对方块
    pmt::pmt_t msg_to_send = pmt::make_dict();
    msg_to_send = pmt::dict_add(msg_to_send, pmt::mp("h1x"), pmt_h1x_local);
    msg_to_send = pmt::dict_add(msg_to_send, pmt::mp("h2x"), pmt_h2x_local);
    message_port_pub(pmt::mp("h_out"), msg_to_send);

    // 6. 统一打 Tag
    add_item_tag(0, nitems_written(0), 
                 pmt::string_to_symbol("ofdm_sync_carr_offset"), 
                 pmt::from_long(carr_offset));

    add_item_tag(0, nitems_written(0), 
                 pmt::string_to_symbol("ofdm_sync_chan_taps"), 
                 pmt_h1x_local);

    // 【核心修改】计算完整的 MIMO H 矩阵并打标
    // 如果是 RX1 块，它拥有 h11, h12 (local)，需要对方的 h21, h22 (remote)
    // 如果是 RX2 块，它拥有 h21, h22 (local)，需要对方的 h11, h12 (remote)
    // 我们这里假设一个通用的逻辑：如果 remote 缓存不为空，就合成 H 矩阵
    if (d_remote_h1x != pmt::PMT_NIL && d_remote_h2x != pmt::PMT_NIL) {
        pmt::pmt_t h_matrix = pmt::make_dict();

        // 逻辑判断：你是 RX1 还是 RX2？
        // 技巧：可以通过判断 d_ref_sym 的内容或者在 GRC 加个参数。
        // 简单的做法是：本地算的永远覆盖对应的位置，remote 的填补空位。
        // 这里以 RX1 视角为例 (h11=local_h1x, h12=local_h2x, h21=remote_h1x, h22=remote_h2x)

        // 注意：你需要根据你在流图中到底是 RX1 还是 RX2 来决定 Key 的对应关系
        // 下面是一个通用的映射逻辑，假设消息传递是交叉的
        h_matrix = pmt::dict_add(h_matrix, pmt::mp("h11"), pmt_h1x_local);
        h_matrix = pmt::dict_add(h_matrix, pmt::mp("h12"), pmt_h2x_local);
        h_matrix = pmt::dict_add(h_matrix, pmt::mp("h21"), d_remote_h1x);
        h_matrix = pmt::dict_add(h_matrix, pmt::mp("h22"), d_remote_h2x);

        add_item_tag(0, nitems_written(0), pmt::mp("mimo_H_matrix"), h_matrix);
    }

    // Copy data symbols
    if (output_items.size() == 2) {
        gr_complex* out_chantaps = ((gr_complex*)output_items[1]);
        memcpy((void*)out_chantaps, (void*)&h1x_taps[0], sizeof(gr_complex) * d_fft_len);
        produce(1, 1);
    }
    memcpy((void*)out,
           (void*)&in[d_n_sync_syms_actual * d_fft_len],  // 跳过实际的3个同步符号
           sizeof(gr_complex) * d_fft_len * d_n_data_syms);

    // Propagate tags
    std::vector<gr::tag_t> tags;
    get_tags_in_range(tags, 0, nitems_read(0), nitems_read(0) + framesize);
    for (unsigned t = 0; t < tags.size(); t++) {
        int offset = tags[t].offset - nitems_read(0);
        if (offset < d_n_sync_syms_actual) {  // 使用实际同步符号数
            offset = 0;
        } else {
            offset -= d_n_sync_syms_actual;  // 使用实际同步符号数
        }
        tags[t].offset = offset + nitems_written(0);
        add_item_tag(0, tags[t]);
    }

    produce(0, d_n_data_syms);
    consume_each(framesize);
    return WORK_CALLED_PRODUCE;
}

} /* namespace mimo */
} /* namespace gr */
