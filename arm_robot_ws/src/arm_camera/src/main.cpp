#include "CameraApi.h"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/opencv.hpp>

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <chrono>
#include <functional>
#include <stdexcept>
#include <string>

#include <sys/stat.h>


class MindVisionCamera : public rclcpp::Node
{
public:

    MindVisionCamera()
        : Node("mindvision_camera"),
          hCamera_(-1),
          g_pRgbBuffer_(nullptr),
          is_mono_(false)
    {
        RCLCPP_INFO(
            this->get_logger(),
            "========================================"
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Starting MindVision camera..."
        );

        RCLCPP_INFO(
            this->get_logger(),
            "========================================"
        );


        /*
         * =====================================================
         * 1. 初始化 MindVision SDK
         * =====================================================
         */
        int status = CameraSdkInit(1);

        if (status != CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "CameraSdkInit failed: %d",
                status
            );

            throw std::runtime_error(
                "CameraSdkInit failed"
            );
        }

        RCLCPP_INFO(
            this->get_logger(),
            "CameraSdkInit success."
        );


        /*
         * =====================================================
         * 2. 枚举相机
         * =====================================================
         */
        int camera_count = 1;

        tSdkCameraDevInfo camera_list;

        status =
            CameraEnumerateDevice(
                &camera_list,
                &camera_count
            );

        RCLCPP_INFO(
            this->get_logger(),
            "CameraEnumerateDevice status = %d, count = %d",
            status,
            camera_count
        );

        if (status != CAMERA_STATUS_SUCCESS)
        {
            throw std::runtime_error(
                "CameraEnumerateDevice failed"
            );
        }

        if (camera_count == 0)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "No MindVision camera found!"
            );

            throw std::runtime_error(
                "No MindVision camera"
            );
        }


        /*
         * =====================================================
         * 3. 初始化相机
         *
         * -1, -1：
         *
         * 不主动指定参数组
         * =====================================================
         */
        status =
            CameraInit(
                &camera_list,
                -1,
                -1,
                &hCamera_
            );

        if (status != CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "CameraInit failed: %d",
                status
            );

            throw std::runtime_error(
                "CameraInit failed"
            );
        }

        RCLCPP_INFO(
            this->get_logger(),
            "MindVision camera initialized."
        );


        /*
         * =====================================================
         * 4. 获取相机能力
         * =====================================================
         */
        tSdkCameraCapbility capability;

        status =
            CameraGetCapability(
                hCamera_,
                &capability
            );

        if (status != CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "CameraGetCapability failed: %d",
                status
            );

            throw std::runtime_error(
                "CameraGetCapability failed"
            );
        }

        RCLCPP_INFO(
            this->get_logger(),
            "CameraGetCapability success."
        );

        RCLCPP_INFO(
            this->get_logger(),
            "bParamInDevice = %d",
            capability.bParamInDevice
        );


        /*
         * =====================================================
         * 5. 从 Qt5 Demo 的 config 文件加载参数
         *
         * 重要：
         *
         * 现在放在 CameraPlay() 之前。
         * =====================================================
         */

        char * parameter_file =
            "/home/orangepi/mindvision/"
            "linuxSDK_V2.1.0.49202602041120/"
            "demo/QT5_Demo/Camera/Configs/"
            "MV-GE507GC-Group0.config";


        RCLCPP_INFO(
            this->get_logger(),
            "========================================"
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Loading camera parameter file:"
        );

        RCLCPP_INFO(
            this->get_logger(),
            "%s",
            parameter_file
        );


        /*
         * -----------------------------------------------------
         * 先检查文件是否真的存在
         * -----------------------------------------------------
         */
        struct stat file_stat;

        if (stat(parameter_file, &file_stat) != 0)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Parameter file does NOT exist!"
            );

            RCLCPP_ERROR(
                this->get_logger(),
                "Path: %s",
                parameter_file
            );

            throw std::runtime_error(
                "Camera parameter file not found"
            );
        }


        RCLCPP_INFO(
            this->get_logger(),
            "Parameter file exists."
        );


        /*
         * -----------------------------------------------------
         * 调用 SDK 加载 config
         * -----------------------------------------------------
         */
        CameraSdkStatus param_status =
            CameraReadParameterFromFile(
                hCamera_,
                parameter_file
            );


        if (param_status != CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "CameraReadParameterFromFile failed: %d",
                param_status
            );

            throw std::runtime_error(
                "Failed to load camera parameter file"
            );
        }


        RCLCPP_INFO(
            this->get_logger(),
            "Camera parameter file loaded successfully."
        );


        /*
         * =====================================================
         * 6. 读取加载后的参数
         *
         * 用来确认 config 是否真正生效
         * =====================================================
         */

        int RPos = 0;
        int GPos = 0;
        int BPos = 0;

        int gamma = 0;
        int contrast = 0;

        double exposure = 0.0;


        CameraSdkStatus gain_status =
            CameraGetGain(
                hCamera_,
                &RPos,
                &GPos,
                &BPos
            );


        CameraSdkStatus gamma_status =
            CameraGetGamma(
                hCamera_,
                &gamma
            );


        CameraSdkStatus contrast_status =
            CameraGetContrast(
                hCamera_,
                &contrast
            );


        CameraSdkStatus exposure_status =
            CameraGetExposureTime(
                hCamera_,
                &exposure
            );


        RCLCPP_INFO(
            this->get_logger(),
            "========================================"
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Parameters AFTER loading .config"
        );

        RCLCPP_INFO(
            this->get_logger(),
            "========================================"
        );


        RCLCPP_INFO(
            this->get_logger(),
            "Gain status = %d",
            gain_status
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Gain: R=%d G=%d B=%d",
            RPos,
            GPos,
            BPos
        );


        RCLCPP_INFO(
            this->get_logger(),
            "Gamma status = %d",
            gamma_status
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Gamma = %d",
            gamma
        );


        RCLCPP_INFO(
            this->get_logger(),
            "Contrast status = %d",
            contrast_status
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Contrast = %d",
            contrast
        );


        RCLCPP_INFO(
            this->get_logger(),
            "Exposure status = %d",
            exposure_status
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Exposure = %f us",
            exposure
        );


        RCLCPP_INFO(
            this->get_logger(),
            "========================================"
        );


        /*
         * =====================================================
         * 7. 设置 ISP 输出格式
         *
         * 注意：
         *
         * config 已经加载完成。
         *
         * 这里根据传感器类型设置最终输出格式。
         * =====================================================
         */

        if (capability.sIspCapacity.bMonoSensor)
        {
            status =
                CameraSetIspOutFormat(
                    hCamera_,
                    CAMERA_MEDIA_TYPE_MONO8
                );

            is_mono_ = true;

            RCLCPP_INFO(
                this->get_logger(),
                "Camera ISP output format: MONO8"
            );
        }
        else
        {
            status =
                CameraSetIspOutFormat(
                    hCamera_,
                    CAMERA_MEDIA_TYPE_RGB8
                );

            is_mono_ = false;

            RCLCPP_INFO(
                this->get_logger(),
                "Camera ISP output format: RGB8"
            );
        }


        if (status != CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "CameraSetIspOutFormat failed: %d",
                status
            );

            throw std::runtime_error(
                "CameraSetIspOutFormat failed"
            );
        }


        /*
         * =====================================================
         * 8. 创建 RGB 图像缓存
         * =====================================================
         */

        int max_width =
            capability.sResolutionRange.iWidthMax;

        int max_height =
            capability.sResolutionRange.iHeightMax;


        RCLCPP_INFO(
            this->get_logger(),
            "Maximum resolution: %d x %d",
            max_width,
            max_height
        );


        g_pRgbBuffer_ =
            static_cast<unsigned char *>(
                malloc(
                    max_width *
                    max_height *
                    3
                )
            );


        if (!g_pRgbBuffer_)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Failed to allocate image buffer."
            );

            throw std::runtime_error(
                "malloc failed"
            );
        }


        /*
         * =====================================================
         * 9. CameraPlay
         *
         * 到这里参数已经加载完成。
         * =====================================================
         */

        status =
            CameraPlay(
                hCamera_
            );


        if (status != CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "CameraPlay failed: %d",
                status
            );

            throw std::runtime_error(
                "CameraPlay failed"
            );
        }


        RCLCPP_INFO(
            this->get_logger(),
            "MindVision camera started."
        );


        /*
         * =====================================================
         * 10. ROS2 图像发布器
         * =====================================================
         */

        image_pub_ =
            this->create_publisher<
                sensor_msgs::msg::Image
            >(
                "/camera/image_raw",
                10
            );


        /*
         * =====================================================
         * 11. 定时取图
         *
         * 33 ms ≈ 30 FPS
         *
         * CameraGetImageBuffer 实际返回速度
         * 由相机帧率决定。
         * =====================================================
         */

        timer_ =
            this->create_wall_timer(
                std::chrono::milliseconds(33),
                std::bind(
                    &MindVisionCamera::captureFrame,
                    this
                )
            );


        RCLCPP_INFO(
            this->get_logger(),
            "Publishing image to /camera/image_raw"
        );

        RCLCPP_INFO(
            this->get_logger(),
            "========================================"
        );
    }


    /*
     * =========================================================
     * 析构
     * =========================================================
     */

    ~MindVisionCamera()
    {
        RCLCPP_INFO(
            this->get_logger(),
            "Stopping MindVision camera..."
        );


        if (hCamera_ >= 0)
        {
            CameraStop(
                hCamera_
            );

            CameraUnInit(
                hCamera_
            );

            hCamera_ = -1;
        }


        if (g_pRgbBuffer_)
        {
            free(
                g_pRgbBuffer_
            );

            g_pRgbBuffer_ = nullptr;
        }


        RCLCPP_INFO(
            this->get_logger(),
            "MindVision camera stopped."
        );
    }


private:


    /*
     * =========================================================
     * 取一帧
     * =========================================================
     */

    void captureFrame()
    {
        tSdkFrameHead frame_info;

        BYTE * raw_buffer = nullptr;


        /*
         * =====================================================
         * CameraGetImageBuffer
         *
         * 1000 ms 超时
         * =====================================================
         */

        int status =
            CameraGetImageBuffer(
                hCamera_,
                &frame_info,
                &raw_buffer,
                1000
            );


        if (status != CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(),
                *this->get_clock(),
                3000,
                "CameraGetImageBuffer failed: %d",
                status
            );

            return;
        }


        /*
         * =====================================================
         * CameraImageProcess
         *
         * SDK 原始数据
         *        ↓
         * RGB8 / MONO8
         *        ↓
         * g_pRgbBuffer_
         * =====================================================
         */

        status =
            CameraImageProcess(
                hCamera_,
                raw_buffer,
                g_pRgbBuffer_,
                &frame_info
            );


        if (status != CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "CameraImageProcess failed: %d",
                status
            );

            CameraReleaseImageBuffer(
                hCamera_,
                raw_buffer
            );

            return;
        }


        /*
         * =====================================================
         * 转换成 OpenCV Mat
         * =====================================================
         */

        cv::Mat image;


        if (is_mono_)
        {
            /*
             * MONO8
             */

            image =
                cv::Mat(
                    frame_info.iHeight,
                    frame_info.iWidth,
                    CV_8UC1,
                    g_pRgbBuffer_
                );
        }
        else
        {
            /*
             * SDK 输出：
             *
             * RGB8
             */

            cv::Mat rgbImage(
                frame_info.iHeight,
                frame_info.iWidth,
                CV_8UC3,
                g_pRgbBuffer_
            );


            /*
             * OpenCV / ROS：
             *
             * BGR8
             */

            cv::cvtColor(
                rgbImage,
                image,
                cv::COLOR_RGB2BGR
            );
        }


        /*
         * =====================================================
         * ROS Header
         * =====================================================
         */

        std_msgs::msg::Header header;

        header.stamp =
            this->get_clock()->now();

        header.frame_id =
            "camera_link";


        /*
         * =====================================================
         * ROS encoding
         * =====================================================
         */

        std::string encoding;

        if (is_mono_)
        {
            encoding = "mono8";
        }
        else
        {
            encoding = "bgr8";
        }


        /*
         * =====================================================
         * OpenCV → ROS Image
         * =====================================================
         */

        auto msg =
            cv_bridge::CvImage(
                header,
                encoding,
                image
            ).toImageMsg();


        /*
         * =====================================================
         * 发布
         * =====================================================
         */

        image_pub_->publish(
            *msg
        );


        /*
         * =====================================================
         * 非常重要：
         *
         * CameraGetImageBuffer 成功以后，
         * 必须 Release
         * =====================================================
         */

        CameraReleaseImageBuffer(
            hCamera_,
            raw_buffer
        );
    }


private:

    int hCamera_;

    unsigned char * g_pRgbBuffer_;

    bool is_mono_;

    rclcpp::Publisher<
        sensor_msgs::msg::Image
    >::SharedPtr image_pub_;

    rclcpp::TimerBase::SharedPtr timer_;
};


int main(
    int argc,
    char ** argv
)
{
    rclcpp::init(
        argc,
        argv
    );


    try
    {
        auto node =
            std::make_shared<
                MindVisionCamera
            >();


        rclcpp::spin(
            node
        );
    }
    catch (
        const std::exception & e
    )
    {
        fprintf(
            stderr,
            "Camera node error: %s\n",
            e.what()
        );
    }


    rclcpp::shutdown();

    return 0;
}