/*
Copyright 2025 Dahlem Center for Machine Learning and Robotics, Freie Universität Berlin

Redistribution and use in source and binary forms, with or without modification, are permitted
provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions
and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of
conditions and the following disclaimer in the documentation and/or other materials provided
with the distribution.

3. Neither the name of the copyright holder nor the names of its contributors may be used to
endorse or promote products derived from this software without specific prior written permission.
THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR
IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <memory>

// ros msgs
#include <nav_msgs/msg/odometry.hpp>

// Pcl
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl/io/pcd_io.h> // point cloud reading/writing
#include <pcl_conversions/pcl_conversions.h> // convert from/to ros


// ros opencv transport
#include <image_transport/image_transport.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <cv_bridge/cv_bridge.hpp>

// ros tf
#include <tf2_ros/transform_listener.h>
#include <tf2/convert.h>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <sstream>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/convert.h>
#include <rclcpp/qos.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

// grid map
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_cv/GridMapCvConverter.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node_options.hpp>
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <std_msgs/msg/empty.hpp>

#include <groundgrid/GroundGrid.hpp>
#include <groundgrid/GroundSegmentation.hpp>

namespace groundgrid{

/**
 **
 **
 ** @ingroup @@
 */
class GroundGridNode : public rclcpp::Node {
   public:
       typedef pcl::PointXYZI PCLPoint;

    /** Constructor.
     */
    GroundGridNode(const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions()) : 
        rclcpp::Node("GroundGridNode", node_options),
        tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_){ 
        
        grid_map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>("/groundgrid/grid_map", rclcpp::SensorDataQoS());
        filtered_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/groundgrid/filtered_cloud", rclcpp::ServicesQoS());

        groundgrid_ = std::make_shared<GroundGrid>(get_clock());

        // GroundGrid parameter handling
        GroundGrid_Config config_gg;
        auto param_pc_cell_var_thres = rcl_interfaces::msg::ParameterDescriptor{};
        param_pc_cell_var_thres.description = "[int] If a cell has at least this many points, the variance of just that cell is used instead of the variance of 3x3 or 5x5 patch";
        config_gg.point_count_cell_variance_thres = declare_parameter<int>("groundgrid/point_count_cell_variance_thres", 30, param_pc_cell_var_thres);
        auto param_max_ring = rcl_interfaces::msg::ParameterDescriptor{};
        param_max_ring.description = "[int] Maximum laser ring for ground detection consideration";
        config_gg.max_ring = declare_parameter<int>("groundgrid/max_ring", 1024, param_max_ring);
        auto param_gp_min_thres = rcl_interfaces::msg::ParameterDescriptor{};
        param_gp_min_thres.description = "[double] If the ground patch layer at a cell is below this value, a cell without the minimum point count can be classified as ground";
        config_gg.groundpatch_detection_minimum_thres = declare_parameter<double>("groundgrid/groundpatch_detection_minimum_thres", 1.0, param_gp_min_thres);
        auto param_dist_factor = rcl_interfaces::msg::ParameterDescriptor{};
        param_dist_factor.description = "[double] Compensates for the geometric dilution of the point density with the distance";
        config_gg.distance_factor = declare_parameter<double>("groundgrid/distance_factor", 0.0001, param_dist_factor);
        auto param_min_dist_factor = rcl_interfaces::msg::ParameterDescriptor{};
        param_min_dist_factor.description = "[double] Minimum value for the distance factor";
        config_gg.min_distance_factor = declare_parameter<double>("groundgrid/min_distance_factor", 0.0005, param_min_dist_factor);
        auto param_min_point_height_thres = rcl_interfaces::msg::ParameterDescriptor{};
        param_min_point_height_thres.description = "[double] Points lower than ground height + threshold are considered ground points [m]";
        config_gg.min_point_height_thres = declare_parameter<double>("groundgrid/min_point_height_thres", 0.3, param_min_point_height_thres);
        auto param_min_point_height_obstacle_thres = rcl_interfaces::msg::ParameterDescriptor{};
        param_min_point_height_obstacle_thres.description = "[double] Points close to obstacles which are lower than ground height + threshold are considered ground points [m]";
        config_gg.min_point_height_obstacle_thres = declare_parameter<double>("groundgrid/min_point_height_obstacle_thres", 0.1, param_min_point_height_obstacle_thres);
        auto param_outlier_tolerance = rcl_interfaces::msg::ParameterDescriptor{};
        param_outlier_tolerance.description = "[double] Outlier detection tolerance [m]";
        config_gg.outlier_tolerance = declare_parameter<double>("groundgrid/outlier_tolerance", 0.1, param_outlier_tolerance);
        auto param_min_ground_patch_detection_point_count_thres = rcl_interfaces::msg::ParameterDescriptor{};
        param_min_ground_patch_detection_point_count_thres.description = "[double] Minimum point count for ground patch detection in percent of expected point count";
        config_gg.min_ground_patch_detection_point_count_thres = declare_parameter<double>("groundgrid/min_ground_patch_detection_point_count_thres", 0.25, param_min_ground_patch_detection_point_count_thres);
        auto param_patch_size_change_distance = rcl_interfaces::msg::ParameterDescriptor{};
        param_patch_size_change_distance.description = "[double] Distance from the center from which on the patch size is increased [m]";
        config_gg.patch_size_change_distance = declare_parameter<double>("groundgrid/patch_size_change_distance", 20.0, param_patch_size_change_distance);
        auto param_occupied_cells_dec_factor = rcl_interfaces::msg::ParameterDescriptor{};
        param_occupied_cells_dec_factor.description = "[double] Occupied cells decrease factor [100/x]%";
        config_gg.occupied_cells_decrease_factor = declare_parameter<double>("groundgrid/occupied_cells_decrease_factor", 5.0, param_occupied_cells_dec_factor);
        auto param_occupied_cells_point_count_factor = rcl_interfaces::msg::ParameterDescriptor{};
        param_occupied_cells_point_count_factor.description = "[double] Occupied cells point count factor [100/%]";
        config_gg.occupied_cells_point_count_factor = declare_parameter<double>("groundgrid/occupied_cells_point_count_factor", 20.0, param_occupied_cells_point_count_factor);
        auto param_min_outlier_detection_ground_confidence = rcl_interfaces::msg::ParameterDescriptor{};
        param_min_outlier_detection_ground_confidence.description = "[double] Minimum ground confidence to consider lower points outliers (5x5 patch)";
        config_gg.min_outlier_detection_ground_confidence = declare_parameter<double>("groundgrid/min_outlier_detection_ground_confidence", 1.25, param_min_outlier_detection_ground_confidence);
        auto param_max_threads = rcl_interfaces::msg::ParameterDescriptor{};
        param_max_threads.description = "[int] Maximum thread count";
        config_gg.max_threads = declare_parameter<int>("groundgrid/max_threads", 4, param_max_threads);
        auto param_horizontal_point_ang_dist = rcl_interfaces::msg::ParameterDescriptor{};
        param_horizontal_point_ang_dist.description = "[double] The LiDAR's horizontal resolution [rad]";
        config_gg.horizontal_point_ang_dist = declare_parameter<double>("groundgrid/horizontal_point_ang_dist", 0.00174532925, param_horizontal_point_ang_dist);
        auto param_min_dist_squared = rcl_interfaces::msg::ParameterDescriptor{};
        param_min_dist_squared.description = "[double] Ignore points closer than the sqrt of this value [m^2]";
        config_gg.min_dist_squared = declare_parameter<double>("groundgrid/min_dist_squared", 12.0, param_min_dist_squared);

        auto param_visualize = rcl_interfaces::msg::ParameterDescriptor{};
        param_visualize.description = "Real-time visualization (impacts run-time performance)";
        bool visualize = declare_parameter<bool>("groundgrid/visualize", false, param_visualize);
        auto param_eval = rcl_interfaces::msg::ParameterDescriptor{};
        param_eval.description = "Evaluation mode: wait for clouds to be processed";
        eval_ = declare_parameter<bool>("groundgrid/evaluation", false, param_eval);

        ground_segmentation_.init(groundgrid_->mDimension, groundgrid_->mResolution, config_gg, visualize);

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // odometry in
        pos_sub_ = create_subscription<nav_msgs::msg::Odometry>("/groundgrid/odometry_in", rclcpp::SensorDataQoS(), std::bind(&groundgrid::GroundGridNode::odom_callback, this, std::placeholders::_1));
        
        // input point cloud
        points_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>("/pointcloud", rclcpp::SystemDefaultsQoS(), std::bind(&groundgrid::GroundGridNode::points_callback, this, std::placeholders::_1));

        groundgrid_->onInit();
   }
   

    /** Destructor.
     */
    virtual ~GroundGridNode() {
    }

    virtual void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr& inOdom){
        auto start = std::chrono::steady_clock::now();
        if(inOdom->header.frame_id != "odom"){
            geometry_msgs::msg::TransformStamped transform;
            getTransform(inOdom->header.frame_id, "odom", transform);
            geometry_msgs::msg::PoseStamped ps;
            tf2::doTransform(inOdom->pose.pose, ps.pose, transform);
            nav_msgs::msg::Odometry odom = *inOdom;
            odom.pose.pose = ps.pose;
            map_ptr_ = groundgrid_->update(std::make_shared<nav_msgs::msg::Odometry>(odom));
        }
        else
            map_ptr_ = groundgrid_->update(inOdom);
        auto end = std::chrono::steady_clock::now();
        RCLCPP_DEBUG_STREAM(get_logger(), "grid map update took " << std::chrono::duration_cast<std::chrono::milliseconds>(end-start).count() << "ms");
    }
    
    void setTransform(const geometry_msgs::msg::TransformStamped& transform_in){
        if(!tf_buffer_.setTransform(transform_in, "user"))
            RCLCPP_ERROR(get_logger(), "Failed to set transform!");
    }

    // void setLiDAR(const LiDAR& lidar){
    //     if(lidar == VELODYNE_64){ //KITTI
    //         RCLCPP_INFO(get_logger(), "Using KITTI parameters");
    //         variance_factor_ = 0.35f;
    //         normals_factor_ = 0.09f;
    //         intensity_factor_ = 0.375f;
    //         intensity_shift_ = 0.075f;
    //     }
    //     else if(lidar == OUSTER_64){ //MulRan
    //         RCLCPP_INFO(get_logger(), "Using MulRan parameters");
    //         variance_factor_ = 0.35f;
    //         normals_factor_ = 0.1f;
    //         intensity_factor_ = 1.0f;
    //         intensity_shift_ = 0.075f;
    //     }
    //     else if(lidar == OUSTER_128){ // HeLIPR Ouster 128
    //         RCLCPP_INFO(get_logger(), "Using HeLIPR Ouster parameters");
    //         variance_factor_ = 0.35f;
    //         normals_factor_ = 0.1f;
    //         intensity_factor_ = 200.0f;
    //         intensity_shift_ = 0.0f;
    //     }
    //     else if(lidar == AVIA){ // HeLIPR Avia
    //         RCLCPP_INFO(get_logger(), "Using HeLIPR Avia parameters");
    //         variance_factor_ = 0.35f;
    //         normals_factor_ = 0.09f;
    //         intensity_factor_ = 50.0f;
    //         intensity_shift_ = 0.0f;
    //     }
    //     else if(lidar == AEVA){ // HeLIPR Aeva
    //         RCLCPP_INFO(get_logger(), "Using HeLIPR Aeva parameters");
    //         variance_factor_ = 0.35f;
    //         normals_factor_ = 0.1f;
    //         intensity_factor_ = 1.0f;
    //         intensity_shift_ = 0.0f;
    //     }
    //     else if(lidar == VELODYNE_32){ // HeLIPR Velo16
    //         RCLCPP_INFO(get_logger(), "Using HeLIPR Aeva parameters");
    //         variance_factor_ = 0.35f;
    //         normals_factor_ = 0.1f;
    //         intensity_factor_ = 64.0f;
    //         intensity_shift_ = 0.0f;
    //     }
    //     else if(lidar == VELODYNE_128){ // Velodyne Alpha Prime 128
    //         RCLCPP_INFO(get_logger(), "Using Velodyne Alpha Prime parameters");
    //         variance_factor_ = 0.35f;
    //         normals_factor_ = 0.1f;
    //         intensity_factor_ = 50.0f;
    //         intensity_shift_ = 0.0f;
    //     }
    //     else
    //         RCLCPP_ERROR(get_logger(), "No parameter set for LiDAR found!");
    // }

    bool getTransform(const std::string& source_frame_id, const std::string& target_frame_id,  
                      geometry_msgs::msg::TransformStamped& transform_out, const tf2::TimePoint& stamp = tf2::TimePointZero){
        try{
            transform_out = tf_buffer_.lookupTransform(target_frame_id, source_frame_id, stamp);
        }
        catch(tf2::TransformException& ex){
            RCLCPP_DEBUG_STREAM(get_logger(), "Failed to get requested transform from " << source_frame_id << " to " << target_frame_id << " reason: " << ex.what());
            return false;
        }
        return true;
    }

    virtual void points_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg){
        auto start = std::chrono::steady_clock::now();
        static size_t time_vals = 0;
        static double avg_time = 0.0;
        static double avg_cpu_time = 0.0;
        static size_t cloud_count = 0;
        ++cloud_count;
        geometry_msgs::msg::TransformStamped mapToBaseTransform, cloudOriginTransform;

        // Map not initialized yet, this means the node hasn't received any odom message so far.
        if(!map_ptr_)
            return;

        try{
            tf_buffer_.canTransform("base_link", "odom", cloud_msg->header.stamp, rclcpp::Duration(1,std::nano::den/10));
            mapToBaseTransform = tf_buffer_.lookupTransform("odom", "base_link", cloud_msg->header.stamp);
            tf_buffer_.canTransform(cloud_msg->header.frame_id, "odom", cloud_msg->header.stamp, rclcpp::Duration(0,std::nano::den/10));
            cloudOriginTransform = tf_buffer_.lookupTransform("odom", "velodyne", cloud_msg->header.stamp);
        }
        catch (tf2::TransformException &ex) {
            RCLCPP_WARN(get_logger(), "Could not get transform for cloud %s",ex.what());
            return;
        }


        geometry_msgs::msg::PointStamped origin;
        origin.header = cloud_msg->header;
        origin.header.frame_id = "velodyne";
        origin.point.x = 0.0f;
        origin.point.y = 0.0f;
        origin.point.z = 0.0f;        
        sensor_msgs::msg::PointCloud2::SharedPtr cloud_transformed = sensor_msgs::msg::PointCloud2::SharedPtr(new sensor_msgs::msg::PointCloud2());
        cloud_transformed->header = cloud_msg->header;
        cloud_transformed->header.frame_id = "odom";

        tf2::doTransform(origin, origin, cloudOriginTransform);

        geometry_msgs::msg::TransformStamped revtransformStamped;
        // Transform cloud into map coordinate system
        if(cloud_msg->header.frame_id != "odom"){
            // Transform to map
            geometry_msgs::msg::TransformStamped transformStamped;

            try{
                transformStamped = tf_buffer_.lookupTransform("odom", cloud_msg->header.frame_id, cloud_msg->header.stamp, rclcpp::Duration(0,std::nano::den/10));
                revtransformStamped = tf_buffer_.lookupTransform(cloud_msg->header.frame_id, "odom", cloud_msg->header.stamp, rclcpp::Duration(0,std::nano::den/10));
            }
            catch (tf2::TransformException &ex) {
                RCLCPP_WARN(get_logger(), "Failed to get map transform for point cloud transformation: %s",ex.what());
                return;
            }
            tf2::doTransform(*cloud_msg, *cloud_transformed, transformStamped);
        }

        auto end = std::chrono::steady_clock::now();
        RCLCPP_DEBUG_STREAM(get_logger(), "cloud transformation took " << std::chrono::duration_cast<std::chrono::milliseconds>(end-start).count() << "ms");

        auto start2 = std::chrono::steady_clock::now();
        const auto& mapSize = map_ptr_->getSize();
	      std::clock_t c_clock = std::clock();
        sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg_out;
        PCLPoint origin_pclPoint;
        origin_pclPoint.x = origin.point.x;
        origin_pclPoint.y = origin.point.y;
        origin_pclPoint.z = origin.point.z;

        // Ground Grid - Ground Point Removal
        cloud_msg_out = ground_segmentation_.filter_cloud(cloud_transformed, origin_pclPoint, mapToBaseTransform, *map_ptr_);
        end = std::chrono::steady_clock::now();
        std::chrono::duration<double> elapsed_seconds = end-start2;
        const double milliseconds = elapsed_seconds.count() * 1000;
        const double c_millis = double(std::clock() - c_clock)/CLOCKS_PER_SEC * 1000;
        avg_time = (milliseconds + time_vals * avg_time)/(time_vals+1);
        avg_cpu_time = (c_millis + time_vals * avg_cpu_time)/(time_vals+1);
        ++time_vals;
        RCLCPP_DEBUG_STREAM(get_logger(), "groundgrid took " << milliseconds << "ms (avg: " << avg_time << "ms)");
        RCLCPP_DEBUG_STREAM(get_logger(), "total cpu time used: " << c_millis << "ms (avg: " << avg_cpu_time << "ms)") ;

        cloud_msg_out->header = cloud_msg->header;
        if(filtered_cloud_pub_->get_subscription_count())
        {
            //put cloud back to sensor frame
            tf2::doTransform(*cloud_msg_out, *cloud_msg_out, revtransformStamped);
            filtered_cloud_pub_->publish(*cloud_msg_out);
        }

        auto& map = *map_ptr_;

        // ros2 removed the header sequence field, so we have to count manually.
        static size_t seq = 0;
        ++seq;

        if(grid_map_pub_->get_subscription_count()){    
            grid_map_msgs::msg::GridMap::UniquePtr grid_map_msg = grid_map::GridMapRosConverter::toMessage(*map_ptr_);
            grid_map_msg->header.stamp = cloud_msg->header.stamp;
            grid_map_pub_->publish(std::move(grid_map_msg));
        }

        image_transport::ImageTransport it(shared_from_this());

        for(const auto& layer : map_ptr_->getLayers()){
            if(layer_pubs_.find(layer) == layer_pubs_.end()){
                layer_pubs_[layer] = it.advertise("/groundgrid/grid_map_cv_"+layer, 10);
            }
            publish_grid_map_layer(layer_pubs_.at(layer), layer, seq, cloud_msg->header.stamp);
        }

        static size_t send_imgs = 0;
        ++send_imgs;

        end = std::chrono::steady_clock::now();
        RCLCPP_DEBUG_STREAM(get_logger(), "overall " << std::chrono::duration_cast<std::chrono::milliseconds>(end-start).count() << "ms - send " << send_imgs << " imgs");
    }

    // transform broadcaster
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    
   protected:
    void publish_grid_map_layer(const image_transport::Publisher& pub, const std::string& layer_name, const int seq = 0, const rclcpp::Time& stamp = rclcpp::Clock(RCL_ROS_TIME).now()){
        cv::Mat img, normalized_img, color_img, mask;
        if(pub.getNumSubscribers()){
            auto& map = *map_ptr_;
            grid_map::GridMapCvConverter::toImage<unsigned char, 1>(map,layer_name,CV_8UC1,img);
            cv::applyColorMap(img, color_img, cv::COLORMAP_JET);

            sensor_msgs::msg::Image::SharedPtr msg = cv_bridge::CvImage(std_msgs::msg::Header(), "8UC3", color_img).toImageMsg();
            msg->header.stamp = stamp;
            pub.publish(msg);
        }
    }

   private:
    /// subscriber
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pos_sub_;

    /// publisher
    rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_cloud_pub_;
    std::unordered_map<std::string, image_transport::Publisher> layer_pubs_;

    /// pointer to the functionality class
    std::shared_ptr<GroundGrid> groundgrid_;

    /// grid map
    std::shared_ptr<grid_map::GridMap> map_ptr_;

    /// Filter class for grid map
    GroundSegmentation ground_segmentation_;

    /// tf stuff
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;


    float variance_factor_ = 0.35f;
    float normals_factor_ = 0.01f;
    float intensity_factor_ = 0.375f;
    float intensity_shift_ = .075f;
};
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<groundgrid::GroundGridNode>());
    rclcpp::shutdown();
    return 0;
}
