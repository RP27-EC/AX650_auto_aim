#include "ArmorTrack.hpp"

template <typename T, class... Args>
void ArmorTrack::unpackArgs(T &&t, Args &&...args)
{   
    



    if constexpr (std::is_same_v<T, LfStack<InputFrameWithNNResults> &>)
    {
        this->updateInfo(t, args...);
    }
    else if constexpr (std::is_same_v<T, LfStack<CaptureInformation> &>)
    {
        t.pop();
        t.push(CaptureInformation{
            .cd = this->track_input_.cd,
            .vd = m_send_data,
            .img = std::move(this->track_mat_)});
        // } else if constexpr (std::is_same_v<T, LfStack<PlotInfo> &>) {
        // if (this->target_.target.state != LOST) {
        //     this->foxgloveInfosUpdate(t);
        // }
    }
    else
    {
        // std::cout << "error type in track." << std::endl;
    }
    this->unpackArgs(args...);
}

template <class... Args>
void ArmorTrack::update(Args &&...args)
{
    this->unpackArgs(args...);
}