#ifndef INCLUDED_MIMO_PRECISION_DECODER_IMPL_H
#define INCLUDED_MIMO_PRECISION_DECODER_IMPL_H

#include <gnuradio/mimo/mimo_precision_decoder.h> // 必须包含这个
#include <complex>
#include <deque>
#include <mutex>
#include <map>

namespace gr {
namespace mimo { // 统一命名空间为 mimo

class mimo_precision_decoder_impl : public mimo_precision_decoder
{
private:
    int d_fft_len;
    int d_path_id;
    int d_items_per_frame;
    int d_max_cache;
    int d_delay_syms;
    float d_alpha;
    float d_lambda_reg;

    std::string d_active_base_ts;
    std::mutex d_buffer_mutex;
    
    std::map<std::string, std::vector<std::complex<float>>> d_remote_y_buffer;
    
    struct fifo_item {
        std::string key;
        std::vector<std::complex<float>> data;
    };
    std::deque<fifo_item> d_local_fifo;

    std::vector<std::complex<float>> d_h11, d_h12, d_h21, d_h22;

    void update_h_smooth(const std::vector<std::complex<float>>& h_a, 
                         const std::vector<std::complex<float>>& h_b, 
                         bool is_local);

public:
    mimo_precision_decoder_impl(int fft_len, int items_per_frame, int path_id, 
                                int max_cache, int delay_syms, float alpha);
    ~mimo_precision_decoder_impl();

    void handle_y_msg(pmt::pmt_t msg);
    void handle_h_local_msg(pmt::pmt_t msg);
    void handle_h_remote_msg(pmt::pmt_t msg);

    int work(int noutput_items,
             gr_vector_const_void_star &input_items,
             gr_vector_void_star &output_items) override;
};

} // namespace mimo
} // namespace gr

#endif
