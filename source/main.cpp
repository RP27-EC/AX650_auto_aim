#include "hikrobot/HikRobot.hpp"
// #include "mindvision/MindVision.hpp"
#include "threadpool/ThreadPool.hpp"
#include <opencv2/opencv.hpp>
// #include "daheng/DaHeng.hpp"
#include "ArmorDetect.hpp"
#include "ArmorTrack.hpp"
#include "function/function.hpp"

#include <cstdlib>

SerialPort sp;

LfStack<InputFrame> message_stack;
LfStack<InputFrameWithNNResults> image_info_stack;
LfStack<CaptureInformation> capture_info_stack;
LfStack<SendData> vision_data_stack;
LfStack<cv::Mat> result_stack;
//#define CAPTURE
#ifdef CAPTURE
#include "Record.hpp"
#endif

int main(int argc, char *argv[])
{
    std::string mode = "debug";
    std::map<std::string, std::string> arg;

    for (int i = 1; i < argc; i += 2)
    {
        arg.insert(std::pair<std::string, std::string>(argv[i], argv[i + 1]));
    }

    if (arg.find("--mode") != arg.end())
    {
        mode = arg["--mode"];
    }
    if (mode == "debug-headless")
    {
        setenv("RP_HEADLESS", "1", 0);
        mode = "debug";
    }
    ThreadPool t_p;

    auto receive = [&]() -> void
    {
        std::cout << "receive thread start." << std::endl;
        HikRobot hik(sp);
        hik.cameraInit();

        // bool camera_error = false;
        // int trigger_mode = 0;
        // Mindvision md_(sp);
        // md_.cameraInit_(trigger_mode);
        // if (!md_.is_hard_trigger_success()) {
        //     trigger_mode = 0;
        //     md_.set_trigger_mode(trigger_mode);
        // }

        // DaHeng dh(sp);
        // dh.cameraInit();

        while (true)
        {
            hik.refreshImage(message_stack);
            // md_.refreshImage(message_stack);
            // dh.refreshImage(message_stack);
        }
    };

    auto process = [&]() -> void
    {
        std::cout << "process thread start." << std::endl;
        ArmorDetect vision(mode);
        while (true)
        {
            vision.detect(message_stack, image_info_stack);
        }
    };

    auto track = [&]() -> void
    {
        std::cout << "track thread start." << std::endl;
        ArmorTrack tracker(sp, mode);
        while (true)
        {
#ifdef CAPTURE
            tracker.update(image_info_stack, capture_info_stack);
#else
            tracker.update(image_info_stack, result_stack);
            //tracker.update_but_no_send(image_info_stack,vision_data_stack);
#endif
        }
    };

#ifdef CAPTURE
    auto capture = [&]() -> void
    {
        std::cout << "capture thread start. " << std::endl;
        Record record;
        while (true)
        {
            auto opt_value = capture_info_stack.pop();
            if (!opt_value.has_value())
            {
                continue;
            }
            record.writeMsg(opt_value.value());
        }
    };
#endif

    auto send_data = [&] -> void
    {   
        bool is_first_time =true;
        SendData vision_data;
        while (true)
        {   
            //尝试获取数据
            std::optional<SendData> optional_vision_data = vision_data_stack.pop();
            
            
            //第一次必须取到有效值
            if(is_first_time)
            {   
                while (!optional_vision_data.has_value())
                {
                    optional_vision_data = vision_data_stack.pop();
                }
                vision_data  = std::move(optional_vision_data.value()); 
                is_first_time = false;
                
            }

            //除了第一次
            if (optional_vision_data.has_value())
            {   
                //有值就更新
                std::cout<<"更新"<<std::endl;
                vision_data = std::move(optional_vision_data.value());
            }

            //发送数据
            sp.send(vision_data);
            std::cout<<"发送成功"<<std::endl;
            this_thread::sleep_for(1ms);

            
        }
        
        
    };


    auto replay = [&]() -> void
    {
        std::cout << "replay thread start." << std::endl;
        cv::namedWindow("replay", cv::WINDOW_NORMAL);
        cv::namedWindow("track", cv::WINDOW_NORMAL);

        cv::VideoCapture cap;
        cap.open("/home/rp/output.mp4");
        if (!cap.isOpened())
        {
            std::cout << "open video error." << std::endl;
            return;
        }

        const int total_frames = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT));
        int frame_idx = 0;   // 当前帧号（给 Trackbar 用）
        int speed_mult = 1;  // 倍速：1 正常，2 加速
        bool paused = false; // 暂停标志

        // Trackbar 回调：仅把用户拖动的值写回 frame_idx
        auto on_trackbar = [](int pos, void *userdata)
        {
            int *idx = static_cast<int *>(userdata);
            *idx = pos;
        };
        cv::createTrackbar("frame", "replay", &frame_idx, total_frames - 1,
                           on_trackbar, &frame_idx);

        // 帮助提示
        std::cout << "[SPACE] pause/resume  [d] next  [a] prev  [w] 2x speed  [q] quit\n"
                     "拖动滑条可任意跳转\n";

        auto last_time = std::chrono::steady_clock::now();

        while (true)
        {
            // =================== 1. 键盘 ===================
            int key = cv::waitKey(1) & 0xff;
            switch (key)
            {
            case ' ':
                paused = !paused;
                break;
            case 'd':
                ++frame_idx;
                paused = true;
                break; // 单步前进
            case 'a':
                --frame_idx;
                paused = true;
                break; // 单步后退
            case 'w':
                speed_mult = (speed_mult == 1 ? 2 : 1);
                break; // 2× / 1×
            case 'q':
                return;
            }

            // =================== 2. 帧号边界 ===================
            frame_idx = std::max(0, std::min(frame_idx, total_frames - 1));
            if (frame_idx >= total_frames)
                break;

            // =================== 3. 读帧并显示 ===================
            cap.set(cv::CAP_PROP_POS_FRAMES, frame_idx);
            InputFrame fd;
            cap >> fd.img;
            if (fd.img.empty())
                break;

            cv::imshow("replay", fd.img);
            cv::setTrackbarPos("frame", "replay", frame_idx); // 同步滑条
            auto opt_result_mat = result_stack.pop();
            if (opt_result_mat)
                cv::imshow("track", *opt_result_mat);

            fd.cd.yaw = 4096.;
            fd.cd.pitch = 4096.;
            fd.cd.roll = 4096.;
            fd.cd.mode = 1;
            fd.cd.my_color = 0;
            fd.timestamp = ::function::getNowTimestamp();

            // =================== 4. 帧率控制 ===================
            if (!paused)
            {
                auto now_time = std::chrono::steady_clock::now();
                int delay_ms = 60 / speed_mult;
                while (now_time - last_time < std::chrono::milliseconds(delay_ms))
                    now_time = std::chrono::steady_clock::now();
                last_time = now_time;
                ++frame_idx; // 正常播放才自动+1
            }

            // =================== 5. 更新数据 ===================
            message_stack.pop();
            message_stack.push(fd);
        }
    };

    t_p.addTask(receive);
    // t_p.addTask(replay);
    t_p.addTask(process);
    t_p.addTask(track);
    //t_p.addTask(send_data);
#ifdef CAPTURE
    t_p.addTask(capture);
#endif

    t_p.run();

    return 0;
}
