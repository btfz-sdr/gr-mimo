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
      d_n_sync_syms(1),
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
      d_n_sync_syms_actual(3)
{
    message_port_register_out(pmt::mp("h_out"));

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

    if (!sync_symbol2.empty() && !sync_symbol3.empty()) {
        if (sync_symbol1.size() != sync_symbol2.size() || 
            sync_symbol1.size() != sync_symbol3.size()) {
            throw std::invalid_argument("sync symbols must have equal length.");
        }
        if (!force_one_sync_symbol) {
            d_n_sync_syms = 2;
        }
    } else {
        // 如果是疏采样先验（梳状导频），开启插值
        if (sync_symbol1[d_first_active_carrier + 1] == gr_complex(0, 0)) {
            d_last_active_carrier++;
            d_interpolate = true;
        }
    }

    d_max_neg_carr_offset = -d_first_active_carrier;
    d_max_pos_carr_offset = d_fft_len - d_last_active_carrier - 1;
    if (max_carr_offset != -1) {
        d_max_neg_carr_offset = std::max(-max_carr_offset, d_max_neg_carr_offset);
        d_max_pos_carr_offset = std::min(max_carr_offset, d_max_pos_carr_offset);
    }
    if (d_max_neg_carr_offset % 2) d_max_neg_carr_offset++;
    if (d_max_pos_carr_offset % 2) d_max_pos_carr_offset--;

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
    set_relative_rate((uint64_t)d_n_data_syms, (uint64_t)(d_n_data_syms + d_n_sync_syms_actual));
    set_tag_propagation_policy(TPP_DONT);
}

ofdm_chanest_vcvc_impl::~ofdm_chanest_vcvc_impl() {}

pmt::pmt_t ofdm_chanest_vcvc_impl::get_current_rx_time(int nitems_read_now)
{
    std::vector<tag_t> tags;
    get_tags_in_range(tags, 0, nitems_read_now, nitems_read_now + d_n_sync_syms_actual);
    for (const auto& tag : tags) {
        if (pmt::eq(tag.key, pmt::mp("rx_time"))) {
            return tag.value;
        }
    }
    return pmt::PMT_NIL;
}

void ofdm_chanest_vcvc_impl::forecast(int noutput_items,
                                      gr_vector_int& ninput_items_required)
{
    ninput_items_required[0] =
        (noutput_items / d_n_data_syms) * (d_n_data_syms + d_n_sync_syms_actual);
}

int ofdm_chanest_vcvc_impl::get_carr_offset(const gr_complex* sync_sym1,
                                            const gr_complex* sync_sym2)
{
    int carr_offset = 0;
    if (!d_corr_v.empty()) {
        float Bg_max = 0;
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

/**
 * 优化点：实现线性插值，消除频域突变造成的时域毛刺
 */
void ofdm_chanest_vcvc_impl::get_chan_taps(const gr_complex* rx_sym,
                                           const std::vector<gr_complex>& ref_sym,
                                           int carr_offset,
                                           std::vector<gr_complex>& taps)
{
    std::fill(taps.begin(), taps.end(), gr_complex(0, 0));
    
    int loop_start = std::max(0, carr_offset);
    int loop_end = std::min(d_fft_len, d_fft_len + carr_offset);

    // 1. 初步估计已知导频位置的信道响应
    for (int i = loop_start; i < loop_end; i++) {
        if (ref_sym[i - carr_offset] != gr_complex(0, 0)) {
            taps[i - carr_offset] = rx_sym[i] / ref_sym[i - carr_offset];
        }
    }

    // 2. 核心优化：线性插值 (Linear Interpolation)
    // 相比于 taps[i] = taps[i-1]，线性插值能让 H 矩阵平滑，减少时域高频噪声
    if (d_interpolate) {
        for (int i = d_first_active_carrier + 1; i < d_last_active_carrier; i += 2) {
            if (i + 1 <= d_last_active_carrier) {
                // 取前后两个已知点的算术平均
                taps[i] = (taps[i - 1] + taps[i + 1]) * 0.5f; 
            } else {
                taps[i] = taps[i - 1];
            }
        }
        // 边界处理
        if (taps[d_last_active_carrier] == gr_complex(0,0)) {
            taps[d_last_active_carrier] = taps[d_last_active_carrier - 1];
        }
    }
}

int ofdm_chanest_vcvc_impl::general_work(int noutput_items,
                                         gr_vector_int& ninput_items,
                                         gr_vector_const_void_star& input_items,
                                         gr_vector_void_star& output_items)
{
    const gr_complex* in = (const gr_complex*)input_items[0];
    gr_complex* out = (gr_complex*)output_items[0];
    const int framesize = d_n_sync_syms_actual + d_n_data_syms;

    int carr_offset = get_carr_offset(in, in + d_fft_len); 

    std::vector<gr_complex> h_a_taps(d_fft_len, 0); 
    std::vector<gr_complex> h_b_taps(d_fft_len, 0);
    get_chan_taps(in + d_fft_len, d_ref_sym, carr_offset, h_a_taps);      
    get_chan_taps(in + 2 * d_fft_len, d_sync_symbol3, carr_offset, h_b_taps); 

    pmt::pmt_t pmt_h_a = pmt::init_c32vector(d_fft_len, h_a_taps);
    
    add_item_tag(0, nitems_written(0), 
                 pmt::string_to_symbol("ofdm_sync_carr_offset"), 
                 pmt::from_long(carr_offset));

    add_item_tag(0, nitems_written(0), 
                 pmt::string_to_symbol("ofdm_sync_chan_taps"), 
                 pmt_h_a);

    pmt::pmt_t curr_rx_time = get_current_rx_time(nitems_read(0));
    if (curr_rx_time != pmt::PMT_NIL) {
        pmt::pmt_t h_dict = pmt::make_dict();
        h_dict = pmt::dict_add(h_dict, pmt::mp("h_a"), pmt::init_c32vector(d_fft_len, h_a_taps));
        h_dict = pmt::dict_add(h_dict, pmt::mp("h_b"), pmt::init_c32vector(d_fft_len, h_b_taps));
        message_port_pub(pmt::mp("h_out"), pmt::cons(curr_rx_time, h_dict));
    }

    if (output_items.size() == 2) {
        gr_complex* out_chantaps = ((gr_complex*)output_items[1]);
        memcpy((void*)out_chantaps, (void*)&h_a_taps[0], sizeof(gr_complex) * d_fft_len);
        produce(1, 1);
    }
    memcpy((void*)out,
           (void*)&in[d_n_sync_syms_actual * d_fft_len],
           sizeof(gr_complex) * d_fft_len * d_n_data_syms);

    std::vector<gr::tag_t> tags;
    get_tags_in_range(tags, 0, nitems_read(0), nitems_read(0) + framesize);
    for (unsigned t = 0; t < tags.size(); t++) {
        int offset = tags[t].offset - nitems_read(0);
        if (offset < d_n_sync_syms_actual) {
            offset = 0;
        } else {
            offset -= d_n_sync_syms_actual;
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
