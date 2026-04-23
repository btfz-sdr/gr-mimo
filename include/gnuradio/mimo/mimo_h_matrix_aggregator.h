/* -*- c++ -*- */
/*
 * Copyright 2026 btfz.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef INCLUDED_MIMO_MIMO_H_MATRIX_AGGREGATOR_H
#define INCLUDED_MIMO_MIMO_H_MATRIX_AGGREGATOR_H

#include <gnuradio/block.h>
#include <gnuradio/mimo/api.h>

namespace gr {
namespace mimo {

/*!
 * \brief <+description of block+>
 * \ingroup mimo
 *
 */
class MIMO_API mimo_h_matrix_aggregator : virtual public gr::block
{
public:
    typedef std::shared_ptr<mimo_h_matrix_aggregator> sptr;

    /*!
     * \brief Return a shared_ptr to a new instance of mimo::mimo_h_matrix_aggregator.
     *
     * To avoid accidental use of raw pointers, mimo::mimo_h_matrix_aggregator's
     * constructor is in a private implementation
     * class. mimo::mimo_h_matrix_aggregator::make is the public interface for
     * creating new instances.
     */
    static sptr make(int fft_len);
};

} // namespace mimo
} // namespace gr

#endif /* INCLUDED_MIMO_MIMO_H_MATRIX_AGGREGATOR_H */
