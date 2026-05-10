// Copyright 2015 Emilie Gillet.
//
// Author: Emilie Gillet (emilie.o.gillet@gmail.com)
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
// 
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
// 
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
// 
// See http://creativecommons.org/licenses/MIT/ for more information.
//
// -----------------------------------------------------------------------------
//
// CV reader channel.

#ifndef MARBLES_CV_READER_CHANNEL_H_
#define MARBLES_CV_READER_CHANNEL_H_

#include "stmlib/stmlib.h"

#include "stmlib/dsp/dsp.h"
#include "stmlib/utils/gate_flags.h"

namespace marbles {

enum PotState {
  POT_STATE_TRACKING,
  POT_STATE_LOCKED,
  POT_STATE_CATCHING_UP
};

class HysteresisFilter {
 public:
  HysteresisFilter() { }
  ~HysteresisFilter() { }
  
  void Init(float threshold) {
    value_ = 0.0f;
    threshold_ = threshold;
  }
  
  inline float Process(float value) {
    float error = value - value_;
    if (error > threshold_) {
      value_ = value - threshold_;
    } else if (error < -threshold_) {
      value_ = value + threshold_;
    }
    return value_;
  }
 private:
  float value_;
  float threshold_;
  
  DISALLOW_COPY_AND_ASSIGN(HysteresisFilter);
};

class CvReaderChannel {
 public:
  CvReaderChannel() { }
  ~CvReaderChannel() { }

  // Because of the large number of initialization parameters, they are
  // passed in one single struct.
  struct Settings {
    float cv_lp;
    float pot_scale;
    float pot_offset;
    float pot_lp;
    float min;
    float max;
    float hysteresis;
    // Top-of-travel dropout compensation. Used to mask a hardware fault
    // where the pot wiper loses contact with the resistive track near the
    // CW end and floats to a fixed mid-rail voltage. When the raw pot input
    // enters [dropout_center +/- dropout_band] AFTER a recent peak greater
    // than (dropout_center + dropout_band + dropout_min_drop), the pot
    // reading is clamped to 1.0. The latch is held for an additional
    // ~10 ms after the value leaves the band, so intermittent wiper
    // contact (rapid flicker) still produces a stable max-rate output.
    // Set dropout_band to 0 to disable.
    float dropout_center;
    float dropout_band;
    float dropout_min_drop;
  };
  
  void Init(float* cv_scale, float* cv_offset, const Settings& settings) {
    cv_scale_ = cv_scale;
    cv_offset_ = cv_offset;
    cv_lp_ = settings.cv_lp;
    pot_scale_ = settings.pot_scale + 2.0f * settings.hysteresis;
    pot_offset_ = settings.pot_offset - settings.hysteresis;
    pot_lp_ = settings.pot_lp;
    min_ = settings.min;
    max_ = settings.max;
    dropout_center_ = settings.dropout_center;
    dropout_band_ = settings.dropout_band;
    dropout_min_drop_ = settings.dropout_min_drop;
  
    raw_cv_value_ = 0.0f;
    cv_value_ = 0.0f;
    pot_value_ = 0.0f;
    stored_pot_value_ = 0.0f;
    attenuverter_value_ = 0.0f;
    previous_pot_value_ = 0.0f;
    peak_pot_ = 0.0f;
    unlatch_counter_ = 0;
    in_dropout_ = false;
    
    gate_flags_ = stmlib::GATE_FLAG_LOW;

    pot_state_ = POT_STATE_TRACKING;
    
    hystereis_filter_.Init(settings.hysteresis);
  }
  
  inline float Process(float pot, float cv) {
    return Process(pot, cv, 1.0f);
  }
  
  inline float Process(float pot, float cv, float attenuverter) {
    // Top-of-travel dropout compensation. Runs on the raw pot value before
    // any low-pass filtering. Only active when dropout_band_ > 0 (configured
    // per-channel in CvReader::channel_settings_); a no-op otherwise.
    //
    // Strategy:
    //   - Maintain a peak follower with instant attack and slow decay.
    //     Decay time constant ~156 ms (alpha = 0.001 at 6.4 kHz Process()
    //     rate) so a real user sweep at any natural speed has peak ~ pot,
    //     but a sudden wiper disconnect leaves peak >> pot for long enough
    //     to trigger the latch.
    //   - Latch when pot is inside the dead band AND (peak - pot) exceeds
    //     dropout_min_drop -- proves the value didn't get there by smooth
    //     rotation through the band.
    //   - Release after the value has been continuously outside the band
    //     for kUnlatchHoldSamples Process() calls (~10 ms). This keeps the
    //     output pinned to max if the wiper is flickering in/out of
    //     contact rather than fully detached.
    if (dropout_band_ > 0.0f) {
      // One-pole peak follower (instant rise, slow fall).
      if (pot > peak_pot_) {
        peak_pot_ = pot;
      } else {
        peak_pot_ += (pot - peak_pot_) * 0.001f;
      }

      const bool in_band = fabsf(pot - dropout_center_) < dropout_band_;
      const bool sudden_drop = (peak_pot_ - pot) > dropout_min_drop_;

      if (in_dropout_) {
        if (in_band) {
          unlatch_counter_ = 0;
        } else {
          // Hold the latch through brief excursions out of the band so
          // that a flickering wiper still produces a stable output.
          static const int kUnlatchHoldSamples = 64;  // ~10 ms at 6.4 kHz
          if (++unlatch_counter_ >= kUnlatchHoldSamples) {
            in_dropout_ = false;
            unlatch_counter_ = 0;
          }
        }
      } else if (in_band && sudden_drop) {
        in_dropout_ = true;
        unlatch_counter_ = 0;
      }

      if (in_dropout_) {
        pot = 1.0f;
      }
    }

    cv *= *cv_scale_;
    cv += *cv_offset_;
    
    gate_flags_ = stmlib::ExtractGateFlags(
        gate_flags_,
        cv > ((gate_flags_ & stmlib::GATE_FLAG_HIGH) ? 0.1f : 0.2f));

    attenuverter -= 0.5f;
    attenuverter = attenuverter * attenuverter * attenuverter * 8.0f;
    ONE_POLE(attenuverter_value_, attenuverter, pot_lp_);

    raw_cv_value_ = cv;
    ONE_POLE(cv_value_, cv, cv_lp_);
    ONE_POLE(pot_value_, pot, pot_lp_);
  
    switch (pot_state_) {
      case POT_STATE_TRACKING:
        stored_pot_value_ = pot_value_;
        previous_pot_value_ = pot_value_;
        break;
    
      case POT_STATE_LOCKED:
        break;
      
      case POT_STATE_CATCHING_UP:
        {
          if (fabs(pot_value_ - previous_pot_value_) > 0.01f) {
            float delta = pot_value_ - previous_pot_value_;

            float skew_ratio = delta > 0.0f
              ? (1.001f - stored_pot_value_) / (1.001f - previous_pot_value_)
              : (0.001f + stored_pot_value_) / (0.001f + previous_pot_value_);
            CONSTRAIN(skew_ratio, 0.1f, 10.0f);
          
            stored_pot_value_ += skew_ratio * delta;
            CONSTRAIN(stored_pot_value_, 0.0f, 1.0f);
          
            if (fabs(stored_pot_value_ - pot_value_) < 0.01f) {
              pot_state_ = POT_STATE_TRACKING;
            }

            previous_pot_value_ = pot_value_;
          }
        }
        break;
    };

    float value = hystereis_filter_.Process(
        cv_value_ * attenuverter_value_ + this->pot());
    CONSTRAIN(value, min_, max_);
  
    return value;
  }

  inline stmlib::GateFlags gate_flags() const { return gate_flags_; }
  inline float cv() const { return cv_value_; }
  inline float scaled_raw_cv() const { return raw_cv_value_; }
  inline float unscaled_cv_lp() const {
    return (cv_value_ - *cv_offset_) / (*cv_scale_);
  }
  
  inline float pot() const {
    return stored_pot_value_ * pot_scale_ + pot_offset_;
  }
  inline float unscaled_pot() const { return pot_value_; }

  inline void LockPot() {
    pot_state_ = POT_STATE_LOCKED;
  }

  inline void UnlockPot() {
    if (pot_state_ == POT_STATE_LOCKED) {
      previous_pot_value_ = pot_value_;
      pot_state_ = POT_STATE_CATCHING_UP;
    }
  }

 private:
  float* cv_scale_;
  float* cv_offset_;
  float raw_cv_value_;
  float cv_lp_;
  float pot_scale_;
  float pot_offset_;
  float pot_lp_;
  float attenuverter_lp_;
  float min_;
  float max_;
  // Top-of-travel dropout compensation parameters; see Settings docs.
  float dropout_center_;
  float dropout_band_;
  float dropout_min_drop_;
  
  // Convert each CV input to a gate, for firmware hacking purposes!
  stmlib::GateFlags gate_flags_;

  PotState pot_state_;

  float cv_value_;
  float pot_value_;  // Value after low-pass filtering.
  float previous_pot_value_;
  float stored_pot_value_;  // The actual parameter value.
  float attenuverter_value_;

  // Dropout detector state.
  float peak_pot_;
  int   unlatch_counter_;
  bool  in_dropout_;
  
  HysteresisFilter hystereis_filter_;

  DISALLOW_COPY_AND_ASSIGN(CvReaderChannel);
};


}  // namespace marbles

#endif  // MARBLES_CV_READER_CHANNEL_H_
