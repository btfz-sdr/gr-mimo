#include "mimo_precision_decoder_impl.h"
#include <gnuradio/io_signature.h>
#include <pmt/pmt.h>

namespace gr {
namespace mimo {

mimo_precision_decoder::sptr
mimo_precision_decoder::make(int fft_len, int items_per_frame, int path_id, 
                             int max_cache, int delay_syms, float alpha)
{
    return gnuradio::make_block_sptr<mimo_precision_decoder_impl>(
        fft_len, items_per_frame, path_id, max_cache, delay_syms, alpha);
}

mimo_precision_decoder_impl::mimo_precision_decoder_impl(
    int fft_len, int items_per_frame, int path_id, int max_cache, int delay_syms, float alpha)
    : gr::sync_block("mimo_precision_decoder",
          gr::io_signature::make(1, 1, sizeof(std::complex<float>) * fft_len),
          gr::io_signature::make2(1, 2,
                      sizeof(std::complex<float>) * fft_len, // 输出 0: complex 向量
                      sizeof(int) * fft_len)),               // 输出 1: int 向量
      d_fft_len(fft_len), 
      d_path_id(path_id),
      d_items_per_frame(items_per_frame), 
      d_max_cache(max_cache), 
      d_delay_syms(delay_syms), 
      d_alpha(alpha), 
      d_lambda_reg(5e-3f), 
      d_active_base_ts("None")
{
    d_h11.assign(d_fft_len, {1.0f, 0.0f});
    d_h12.assign(d_fft_len, {0.0f, 0.0f});
    d_h21.assign(d_fft_len, {0.0f, 0.0f});
    d_h22.assign(d_fft_len, {1.0f, 0.0f});

    for(int i=0; i<d_delay_syms; ++i) {
        d_local_fifo.push_back({"None", std::vector<std::complex<float>>(d_fft_len, 0)});
    }

    message_port_register_in(pmt::intern("y_in"));
    message_port_register_out(pmt::intern("y_out"));
    message_port_register_in(pmt::intern("h_local_in"));
    message_port_register_in(pmt::intern("h_remote_in"));

    set_msg_handler(pmt::intern("y_in"), [this](pmt::pmt_t msg) { handle_y_msg(msg); });
    set_msg_handler(pmt::intern("h_local_in"), [this](pmt::pmt_t msg) { handle_h_local_msg(msg); });
    set_msg_handler(pmt::intern("h_remote_in"), [this](pmt::pmt_t msg) { handle_h_remote_msg(msg); });
}

mimo_precision_decoder_impl::~mimo_precision_decoder_impl() {}

// 处理远程接收信号
// 接收来自另一个协同节点的接收信号 y
// 将接收到的信号与其时间戳 key 一起存储到 d_remote_y_buffer 地图中，以便在 work 函数中按 key 查找
void mimo_precision_decoder_impl::handle_y_msg(pmt::pmt_t msg) {
    if (pmt::is_pair(msg)) {
        std::string ts_str = pmt::write_string(pmt::car(msg));
        pmt::pmt_t data_pmt = pmt::cdr(msg);
        
        if(pmt::is_c32vector(data_pmt)) {
            std::lock_guard<std::mutex> lock(d_buffer_mutex);
            d_remote_y_buffer[ts_str] = pmt::c32vector_elements(data_pmt);
            
            if (d_remote_y_buffer.size() > (size_t)d_max_cache) {
                d_remote_y_buffer.erase(d_remote_y_buffer.begin());
            }
        }
    }
}

// 更新信道矩阵
// 这是信道融合与平滑的核心
// 根据 d_path_id 和 is_local 标志，决定将接收到的 h_a, h_b 信息更新到 d_h11, d_h12, d_h21, d_h22 中的哪个位置
// 使用指数平滑 (1-d_alpha) * old_value + d_alpha * new_value 来更新信道系数，使其随时间缓慢变化，适应信道的慢衰落
void mimo_precision_decoder_impl::update_h_smooth(
    const std::vector<std::complex<float>>& h_a, 
    const std::vector<std::complex<float>>& h_b, bool is_local) 
{
    std::lock_guard<std::mutex> lock(d_buffer_mutex);
    auto update = [this](std::vector<std::complex<float>>& target, const std::vector<std::complex<float>>& src) {
        if(src.size() != (size_t)d_fft_len) return;
        for(int i=0; i<d_fft_len; ++i) 
            target[i] = (1.0f - d_alpha) * target[i] + d_alpha * src[i];
    };

    if (d_path_id == 1) {
        if (is_local) { update(d_h11, h_a); update(d_h12, h_b); }
        else { update(d_h21, h_a); update(d_h22, h_b); }
    } else {
        if (is_local) { update(d_h21, h_a); update(d_h22, h_b); }
        else { update(d_h11, h_a); update(d_h12, h_b); }
    }
}

// handle_h_local_msg() / handle_h_remote_msg() - 处理信道估计
// 分别接收来自本地和远程节点的信道估计结果 (h_a, h_b)
// 这些 h_a, h_b 被认为是信道矩阵 H 的不同行或列的部分信息
void mimo_precision_decoder_impl::handle_h_local_msg(pmt::pmt_t msg) {
    try {
        pmt::pmt_t dict = pmt::cdr(msg);
        pmt::pmt_t ha_pmt = pmt::dict_ref(dict, pmt::intern("h_a"), pmt::PMT_NIL);
        pmt::pmt_t hb_pmt = pmt::dict_ref(dict, pmt::intern("h_b"), pmt::PMT_NIL);
        if(pmt::is_c32vector(ha_pmt) && pmt::is_c32vector(hb_pmt)) {
            update_h_smooth(pmt::c32vector_elements(ha_pmt), pmt::c32vector_elements(hb_pmt), true);
        }
    } catch (...) {}
}

void mimo_precision_decoder_impl::handle_h_remote_msg(pmt::pmt_t msg) {
    try {
        pmt::pmt_t dict = pmt::cdr(msg);
        pmt::pmt_t ha_pmt = pmt::dict_ref(dict, pmt::intern("h_a"), pmt::PMT_NIL);
        pmt::pmt_t hb_pmt = pmt::dict_ref(dict, pmt::intern("h_b"), pmt::PMT_NIL);
        if(pmt::is_c32vector(ha_pmt) && pmt::is_c32vector(hb_pmt)) {
            update_h_smooth(pmt::c32vector_elements(ha_pmt), pmt::c32vector_elements(hb_pmt), false);
        }
    } catch (...) {}
}

int mimo_precision_decoder_impl::work(int noutput_items,
                                      gr_vector_const_void_star &input_items,
                                      gr_vector_void_star &output_items)
{
    const auto *in = (const std::complex<float> *)input_items[0];
    auto *out = (std::complex<float> *)output_items[0];
    
    // 新增：获取第二个输出端口指针（用于输出状态 0/1）
    int *out_status = nullptr;
    if (output_items.size() >= 2) {
        out_status = (int *)output_items[1];
    }

    std::vector<tag_t> tags;
    get_tags_in_window(tags, 0, 0, noutput_items);

    for (int i = 0; i < noutput_items; i++) {
        // 1) 处理标签: 读取 rx_time 标签，用于建立时间同步和帧对齐，生成一个唯一的 key (例如 timestamp_frame_index)
        // 一个帧的 payload = 10 个 item, 我们每个 item 通过 msg 发出，并打上 时间戳+item_offset 级别的标签（方便对齐）
        for (const auto& tag : tags) {
            if (tag.offset == nitems_read(0) + i && tag.key == pmt::intern("rx_time")) {
                // 关键修复 2：使用 write_string 处理 rx_time (Pair 类型)
                d_active_base_ts = pmt::write_string(tag.value);
            }
        }

        std::string curr_key = d_active_base_ts + "_" + std::to_string((nitems_read(0) + i) % d_items_per_frame);

        if (d_active_base_ts != "None") {
            std::vector<std::complex<float>> current_vec(&in[i * d_fft_len], &in[(i + 1) * d_fft_len]);
            // 发送 y_out 给另一端，key 使用 intern 过的符号以提高效率
            message_port_pub(pmt::intern("y_out"), pmt::cons(pmt::intern(curr_key), pmt::init_c32vector(d_fft_len, current_vec)));
        }

        // 2) 延迟线 (FIFO): 将当前 key 和信号放入一个延迟队列 d_local_fifo，然后取出队列前端（已延迟了 d_delay_syms 个符号）的旧信号 old_item。
        // 这个 old_item 是本地稍早前接收到的信号。
        d_local_fifo.push_back({curr_key, std::vector<std::complex<float>>(&in[i * d_fft_len], &in[(i + 1) * d_fft_len])});
        fifo_item old_item = d_local_fifo.front();
        d_local_fifo.pop_front();

        // 3) MIMO 检测
        // 查看是否有来自远程节点的、与 old_item.key 相匹配的接收信号 y_remote
        // 如果有匹配信号:
        // - 遍历 d_fft_len 个子载波
        // - 对于每个子载波 k，使用当前存储的 2x2 信道矩阵 H (d_h11[k], d_h12[k], d_h21[k], d_h22[k])
        // - 计算行列式 det = H11*H22 - H12*H21，并计算带正则化项的倒数 inv_det = conj(det) / (|det|^2 + lambda_reg)。这就是 ZF/MMSE 的核心
        // - 根据 d_path_id (1 或 2) 决定解码哪个数据流，应用相应的 ZF 公式：
        // 如果没有匹配信号: 
        // - 执行降级模式，对本地信号做简单的信道逆滤波，性能大幅下降
        std::lock_guard<std::mutex> lock(d_buffer_mutex);
      
#if 0
        static unsigned int debug_counter = 0;
        // 增加调试计数器
        debug_counter++;

        // 每隔 1 次打印一次缓冲区状态
        if (debug_counter % 1 == 0) {
            std::cout << "----------------------------------------" << std::endl;
            std::cout << "[DEBUG] 当前寻找 Key: " << old_item.key << std::endl;
            std::cout << "[DEBUG] 远程缓冲区大小: " << d_remote_y_buffer.size() << std::endl;

            // 打印缓冲区中所有的 Key
            if (d_remote_y_buffer.empty()) {
                std::cout << "[DEBUG] 缓冲区为空 (可能消息未到达或已过期)" << std::endl;
            } else {
                std::cout << "[DEBUG] 缓冲区中的 Keys: ";
                // 只打印前几个，防止刷屏
                int print_cnt = 0;
                for (const auto& pair : d_remote_y_buffer) {
                    if (print_cnt++ > 5) { std::cout << "..."; break; }
                    std::cout << "{" << pair.first << "} ";
                }
                std::cout << std::endl;
            }
        }
#endif
        bool is_match = false; // 用于记录匹配状态
        if (d_remote_y_buffer.count(old_item.key)) {
            is_match = true;
            const auto& y_remote = d_remote_y_buffer[old_item.key];
            for (int k = 0; k < d_fft_len; k++) {
                std::complex<float> det = d_h11[k] * d_h22[k] - d_h12[k] * d_h21[k];
                std::complex<float> inv_det = std::conj(det) / (std::norm(det) + d_lambda_reg);

                if (d_path_id == 1) {
                    out[i * d_fft_len + k] = (d_h22[k] * old_item.data[k] - d_h12[k] * y_remote[k]) * inv_det;
                } else {
                    out[i * d_fft_len + k] = (-d_h21[k] * y_remote[k] + d_h11[k] * old_item.data[k]) * inv_det;
                }
            }

            // --- 优化点：清理旧数据 ---
            // 既然当前的 old_item.key 已经成功处理，那么缓冲区里所有比它“老”的数据都没用了
            // 注意：这里假设 Key 的字符串排序（字典序）与时间顺序一致（例如时间戳格式为 秒.微秒）
            auto it = d_remote_y_buffer.begin();
            while (it != d_remote_y_buffer.end()) {
                if (it->first < old_item.key) {
                    it = d_remote_y_buffer.erase(it); // 删除旧数据并更新迭代器
                } else {
                    ++it; // 遇到比当前新的数据，停止或跳过（保留未来的数据以防乱序）
                }
            }

            // 可选：处理完当前匹配项后，也可以将其从缓冲区移除，防止内存无限增长
            d_remote_y_buffer.erase(old_item.key);
            // printf("A-match\n");
        } else {
            is_match = false;
            // 回退模式：若无匹配数据，则进行简单的单通道增益补偿
            for (int k = 0; k < d_fft_len; k++) {
                std::complex<float> h_eff = (d_path_id == 1) ? d_h11[k] : d_h22[k];
                out[i * d_fft_len + k] = old_item.data[k] * (1.0f / (std::norm(h_eff) + 1e-3f)) * std::conj(h_eff) * 0.1f;
            }
            // printf("B-not match\n");
        }
        
        // 新增：向第二个端口输出状态
        if (out_status) {
            for (int k = 0; k < d_fft_len; k++) {
                out_status[i * d_fft_len + k] = is_match ? 1 : 0;
            }
        }
    }

    return noutput_items;
}

} // namespace mimo
} // namespace gr
