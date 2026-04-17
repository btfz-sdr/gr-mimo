/* -*- c++ -*- */
/*
 * Copyright 2026 btfz.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef INCLUDED_MIMO_OFDM_CHANEST_VCVC_H
#define INCLUDED_MIMO_OFDM_CHANEST_VCVC_H

#include <gnuradio/block.h>
#include <gnuradio/mimo/api.h>

namespace gr {
namespace mimo {

/*!
 * \brief <+description of block+>
 * \ingroup mimo
 *
 */
class MIMO_API ofdm_chanest_vcvc : virtual public gr::block
{
public:
    typedef std::shared_ptr<ofdm_chanest_vcvc> sptr;

        /*!
     * \param sync_symbol1 First synchronisation symbol in the frequency domain.
     *                     Its length must be the FFT length. For Schmidl & Cox
     *                     synchronisation, every second sub-carrier has to be zero.
     * \param sync_symbol2 Second synchronisation symbol in the frequency domain.
     *                     Must be equal to the FFT length, or zero length if
     *                     only one synchronisation symbol is used. Using this
     *                     symbol is how synchronisation is described in [1].
     *                     Leaving this empty forces us to interpolate the
     *                     equalizer taps.
     *                     If you are using an unusual sub-carrier configuration
     *                     (e.g.  because of OFDMA), this sync symbol is used to
     *                     identify the active sub-carriers. If you only have
     *                     one synchronisation symbol, set the active sub-carriers
     *                     to a non-zero value in here, and set \p force_one_sync_symbol
     *                     parameter to true.
     * \param n_data_symbols The number of data symbols following each set of
     *                       synchronisation symbols. Must be at least 1.
     * \param eq_noise_red_len If non-zero, noise reduction for the equalizer
     *                         taps is done according to [2]. In this case, it
     *                         is the channel influence time in number of samples.
     *                         A good value is usually the length of the cyclic prefix.
     * \param max_carr_offset Limit the number of sub-carriers the frequency
     *                        offset can maximally be. Leave this zero to try
     *                        all possibilities.
     * \param force_one_sync_symbol See \p sync_symbol2.
     */
    static sptr make(const std::vector<gr_complex>& sync_symbol1,
                     const std::vector<gr_complex>& sync_symbol2,
                     const std::vector<gr_complex>& sync_symbol3,
                     int n_data_symbols,
                     int eq_noise_red_len = 0,
                     int max_carr_offset = -1,
                     bool force_one_sync_symbol = false);
};

} // namespace mimo
} // namespace gr

#endif /* INCLUDED_MIMO_OFDM_CHANEST_VCVC_H */
