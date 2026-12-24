#include "source_decoder.hpp"
#include <cstdio>
#include <thread>
#include <chrono>
namespace hal {
void SourceDecoder::suspend(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(suspended_==on)return;
    suspended_=on;++generation_;
    if(active_)active_->cleanup();
}
bool SourceDecoder::suspended() const {
    std::lock_guard<std::mutex> lock(mutex_);return suspended_ && !active_;
}
void SourceDecoder::hold_live(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(live_held_==on)return;
    live_held_=on;
    if(on && active_ && !playing_){++generation_;active_->cleanup();}
}
bool SourceDecoder::live_released() const {
    std::lock_guard<std::mutex> lock(mutex_);return live_held_ && !(active_ && !playing_);
}
void SourceDecoder::playback(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(wanted_==on)return;
    wanted_=on;paused_=false;++generation_;playback_failed_=false;
    wake_.notify_all();
    if(active_)active_->cleanup();
}
void SourceDecoder::pause_input(bool on) {
    std::lock_guard<std::mutex> lock(mutex_);paused_=on;
    if(active_ && wanted_ && playing_ && active_generation_==generation_)active_->pause_input(on);
}
void SourceDecoder::restart_playback() {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!wanted_)return;
    ++generation_;playback_failed_=false;
    if(active_)active_->cleanup();
}
bool SourceDecoder::playback_ready() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_ && wanted_ && playing_ && active_generation_==generation_;
}
void SourceDecoder::feed_playback(void* data,int len,int64_t pts,uint64_t recv,uint8_t nal,bool key) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(active_ && wanted_ && playing_ && active_generation_==generation_)
        active_->feed_packet_to_decoder(data,len,pts,recv,nal,0,0,key);
}
void SourceDecoder::feed_packet_to_decoder(void* data,int len,int64_t pts,uint64_t recv,uint8_t nal,uint32_t enc,uint32_t proc,bool key) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(nal>=32 && nal<=34 && len>0 && len<=65536)
        live_parameters_[nal-32].assign(static_cast<uint8_t*>(data),static_cast<uint8_t*>(data)+len);
    if(active_ && !wanted_ && !playing_ && active_generation_==generation_) {
        active_->set_next_slice_times(std::move(next_slice_times_));
        active_->feed_packet_to_decoder(data,len,pts,recv,nal,enc,proc,key);
    }
}
// A live picture by reference: no parameter sets come this way to keep.
void SourceDecoder::feed_picture(const bus::PictureRef& pic,int64_t pts,uint64_t recv,uint8_t nal,uint32_t enc,uint32_t proc) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(active_ && !wanted_ && !playing_ && active_generation_==generation_) {
        active_->set_next_slice_times(std::move(next_slice_times_));
        active_->feed_picture(pic,pts,recv,nal,enc,proc);
    }
}
bool SourceDecoder::keyframe_in() const {
    std::lock_guard<std::mutex> lock(mutex_);
    // A player is not a live-stream loss and must not trigger IDR requests.
    return suspended_ || live_held_ || wanted_ || (active_ && !playing_ && active_generation_==generation_ && active_->keyframe_in());
}
bool SourceDecoder::playback_wanted() const {
    std::lock_guard<std::mutex> lock(mutex_);return wanted_;
}
uint64_t SourceDecoder::last_frame_us() const {
    std::lock_guard<std::mutex> lock(mutex_);return active_?active_->last_frame_us():0;
}
void SourceDecoder::cleanup() {
    quit_=true;wake_.notify_all();std::lock_guard<std::mutex> lock(mutex_);if(active_)active_->cleanup();
}
void SourceDecoder::run_frame() {
    unsigned live_retries = 0;
    while(!quit_ && !*stop_) {
        bool held;
        {std::lock_guard<std::mutex> lock(mutex_);held=suspended_ || (live_held_ && !wanted_);}
        if(held){std::this_thread::sleep_for(std::chrono::milliseconds(10));continue;}
        bool session_playback;
        uint64_t session_generation;
        {std::unique_lock<std::mutex> lock(mutex_);
         // Offline UI needs no decoder until the user starts a recording.
         if(!live_ && !wanted_) {
             wake_.wait_for(lock,std::chrono::milliseconds(50),[&]{return wanted_ || quit_ || *stop_;});
             if(!wanted_)continue;
         }
         session_playback=wanted_;session_generation=generation_;}
        try {
            auto next=factory_();
            {std::lock_guard<std::mutex> lock(mutex_);
             if(quit_ || *stop_)break;
             if(session_generation!=generation_ || suspended_ || (live_held_ && !session_playback))continue;
             active_=next;playing_=session_playback;active_generation_=session_generation;
             next->pause_input(playing_ && paused_);
             if(!playing_) for(size_t i=0;i<live_parameters_.size();++i) {
                 auto& p=live_parameters_[i];if(!p.empty()) next->feed_packet_to_decoder(p.data(),int(p.size()),0,0,uint8_t(32+i),0,0);
             }}
            next->run_frame();
            {bus::AfterUnlock say(stderr);
             std::lock_guard<std::mutex> lock(mutex_);
             // A live decoder that showed pictures gives the retry back, however
             // it ended: one that ran and made way for a playback too, or a
             // failure at boot used it up for the whole session.
             if(!session_playback && next->last_frame_us())live_retries=0;
             if(next->failed() && session_generation==generation_) {
                 if(!session_playback) {
                     // A stalled decoder can be recreated without restarting
                     // RF, the recorder, UI or HDMI. Bound failures that never
                     // produce a frame; device-open failures remain terminal.
                     if(!quit_ && !*stop_ && live_retries++==0)
                         say("decoder source: restarting failed live decoder "
                                        "(one restart; a decoder that shows pictures earns it back)\n");
                     else {
                         // Run 54: terminal was silent - failed_ set, the
                         // worker broke out, and the log's last word was
                         // the decoder's own error with no verdict.
                         say("decoder source: live decoder failed again with no "
                                        "picture shown - no more restarts, restart the receiver\n");
                         failed_=true;
                     }
                 }
                 else {
                     say("decoder source: playback decoder failed - playback stopped, live video unaffected\n");
                     playback_failed_=true;wanted_=false;++generation_;
                 }
             }
             active_.reset();}
            if(failed_)break;
        } catch(const std::exception& e) {
            fprintf(stderr,"decoder source: %s\n",e.what());
            std::lock_guard<std::mutex> lock(mutex_);active_.reset();
            if(session_generation!=generation_)continue;
            if(session_playback) {playback_failed_=true;wanted_=false;++generation_;}
            else {failed_=true;break;}
        }
    }
}
}
