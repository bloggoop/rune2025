#include<algorithm>
#include "OpenVINO/OpenVINO_rune.hpp"

namespace rune {

  OpenVINO_rune::OpenVINO_rune(std::string red_model_path, std::string blue_model_path, bool isRed, cv::Size target_size, float iou_threshlod)
    : red_model_path_(red_model_path), blue_model_path_(blue_model_path), isRed_(isRed), target_size_(target_size), iou_threshlod_(iou_threshlod)
  {
    ov::Core core;
    if (isRed) {
      model_ = core.read_model(red_model_path_);
    }
    else {
      model_ = core.read_model(blue_model_path_);
    }
    compiled_model_ = std::make_shared<ov::CompiledModel>(core.compile_model(model_, "CPU"));
    infer_request_ = std::make_shared<ov::InferRequest>(compiled_model_->create_infer_request());
  }

  OpenVINO_rune::OpenVINO_rune(std::string model_path, cv::Size target_size, float iou_threshlod, bool out_or_target)
    : model_path_(model_path), target_size_(target_size), iou_threshlod_(iou_threshlod)
  {
    if(out_or_target) num_keypoints_ = NUM_KEYPOINTS_out;
    else num_keypoints_ = NUM_KEYPOINTS_target;
    ov::Core core;
    model_ = core.read_model(model_path);
    compiled_model_ = std::make_shared<ov::CompiledModel>(core.compile_model(model_, "CPU"));
    infer_request_ = std::make_shared<ov::InferRequest>(compiled_model_->create_infer_request());
  }
  OpenVINO_rune::~OpenVINO_rune() = default;

  void OpenVINO_rune::letterBox(cv::Mat& img) {
    // std::cout<<"enter letterBox()"<<std::endl;
    if(img.empty()) {
        std::cout<<"empty image!"<<std::endl;
        return;
    }
    int img_w = img.cols;
    int img_h = img.rows;
    int target_w = target_size_.width;
    int target_h = target_size_.height;
    float scale = std::min(float(target_w) / img_w, float(target_h) / img_h);
    int resize_w = int(img_w * scale);
    int resize_h = int(img_h * scale);
    int pad_w = (target_w - resize_w);
    int pad_h = (target_h - resize_h);
    int pad_w_r = (target_w - resize_w) - pad_w;
    int pad_h_b = (target_h - resize_h) - pad_h;

    // std::cout<<"img_w: "<<img_w<<" img_h: "<<img_h<<" target_w: "<<target_w<<" target_h: "<<target_h<<" scale: "<<scale<<" resize_w: "<<resize_w<<" resize_h: "<<resize_h<<" pad_w: "<<pad_w<<" pad_h: "<<pad_h<<" pad_w_r: "<<pad_w_r<<" pad_h_b: "<<pad_h_b<<std::endl;
    transform_matrix_ << 
    1.0 / scale, 0, -pad_w / scale,
      0, 1.0 / scale, -pad_h / scale,
      0, 0, 1;

    // std::cout<<"0"<<std::endl;
    cv::resize(img, img, cv::Size(resize_w, resize_h));
    // std::cout<<"1"<<std::endl;
    cv::copyMakeBorder(img, img, pad_h, pad_h_b, pad_w, pad_w_r, cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));
    // std::cout<<"2"<<std::endl;
  }

  bool OpenVINO_rune::generateCandidates(std::vector<PosePoints>& points_info, const cv::Mat& output_buffer, float box_threshlod) {
    // std::cout << "enter generateCandidates()" << std::endl;
    for (int i = 0; i < output_buffer.cols; i++) {
      float confidence = output_buffer.at<float>(4, i);
      if (confidence < box_threshlod) {
        continue;
      }

      PosePoints points;
      // 存入关键点信息和置信度到PosePoints结构体
      points.prob = confidence;
      std::vector<cv::Point2f> keypoints;
      for (int j = 0; j < num_keypoints_; j++) {
        float x = output_buffer.at<float>(5 + j * 3, i);
        float y = output_buffer.at<float>(6 + j * 3, i);
        points.keypoints.emplace_back(cv::Point2f(x, y));
      }

      float up_left_x = output_buffer.at<float>(0, i) - output_buffer.at<float>(2, i)/2;
      float up_left_y = output_buffer.at<float>(1, i) - output_buffer.at<float>(3, i)/2;
      cv::Point2f up_left(up_left_x, up_left_y);
      float down_right_x = output_buffer.at<float>(0, i) + output_buffer.at<float>(2, i)/2;
      float down_right_y = output_buffer.at<float>(1, i) + output_buffer.at<float>(3, i)/2;
      cv::Point2f down_right(down_right_x, down_right_y);
      cv::Rect2f rect(up_left, down_right);
      points.box = rect;

      points_info.emplace_back(points);
      // for (int j = 0; j < output_buffer.rows; j++) {
      //   std::cout << output_buffer.at<float>(j, i) << " ";
      // }
      // std::cout <<""<<std::endl;
    }

    if(points_info.size() == 0) return false;
    else return true;
    //解码得到框坐标和置信度
    // for (int i = 0; i < num_anchors; i++) {
    //     int grid_h = grid_strides[i].g1;
    //     int grid_w = grid_strides[i].g0;
    //     int stride = grid_strides[i].stride;
    //     //得到置信度
    //     float confidence = output_buffer.at<float>(8400, 4);
    //     if (confidence < conf_threshlod&& confidence>0) {
    //         std::cout<<"confidence: "<<confidence<<std::endl;
    //         continue;
    //     }
    //     // std::cout<<"grid_h: "<<grid_h<<" grid_w: "<<grid_w<<" stride: "<<stride<<std::endl;
    // }
  }

  float OpenVINO_rune::calculate_iou(cv::Rect a, cv::Rect b) {
    // std::cout<<"enter calculate_iou()"<<std::endl;
    cv::Rect intersection = a & b;
    if (intersection.area() == 0) {
      return 0;
    }
    cv::Rect union_set = a | b;
    return float(intersection.area()) / float(union_set.area());
  }

  PosePoints OpenVINO_rune::nms(std::vector<PosePoints>& points_info) {
    // std::cout<<"enter nms()"<<std::endl;
    // std::sort(points_info.begin(), points_info.end(), [](const PosePoints& a, const PosePoints& b) {
    //   return a.prob > b.prob;
    // });
    PosePoints result;
    // std::cout<<'1'<<std::endl;
    int points_info_num = points_info.size();
    // std::cout<<'2'<<std::endl;
    for(int i = 0; i < points_info_num; i++){
      // std::cout<<i<<std::endl;
      if(i == 0) result = points_info[0];
      else if (points_info[i].prob > result.prob){
        result = points_info[i];
      }
    }
    // std::cout<<"confidence: "<<points_info[0].prob<<std::endl;
    return result;
    // TODO：对不同的类型取最大box，但是大符目前就一个类型
    // std::array<PosePoints, NUM_CLASS> candidates;
    // bool red_ready = false;
    // bool blue_ready = false;
    // for (auto pinfo : points_info) {
    //   if (pinfo.class_color == Color::RED && !red_ready) {
    //     candidates[0] = pinfo;
    //     red_ready = true;
    //   }
    //   else if (pinfo.class_color == Color::BLUE && !blue_ready) {
    //     candidates[1] = pinfo;
    //     blue_ready = true;
    //   }
    //   else if (red_ready && blue_ready) {
    //     break;
    //   }
    // }
  }

  void OpenVINO_rune::transform_points_letbox_2_realimg(std::vector<cv::Point2f>& points_info) {
    // std::cout<<"enter transform_points_letbox_2_realimg()"<<std::endl;
    const int size = points_info.size();
    std::vector <int> x(size);
    std::vector <int> y(size);
    for (int i = 0; i < size; i++) {
      x.push_back(points_info[i].x);
      y.push_back(points_info[i].y);
    }

    Eigen::Matrix <float, 3, Eigen::Dynamic> letterbox_points_matrix (3, size);
    for( int i = 0; i < size; i++) {
        letterbox_points_matrix(0, i) = x[i];
        letterbox_points_matrix(1, i) = y[i];
        letterbox_points_matrix(2, i) = 1;
    }

    Eigen::Matrix <float, 3, Eigen::Dynamic> real_matrix = transform_matrix_ * letterbox_points_matrix;

    for (int i = 0; i < size; i++) {
      points_info[i].x = real_matrix(0, i);
      points_info[i].y = real_matrix(1, i);
    }
  }
  void OpenVINO_rune::transform_points_letbox_2_realimg(cv::Rect &rect) {
    // std::cout<<"enter transform_points_letbox_2_realimg()"<<std::endl;
    double x[4];
    double y[4];
    x[0] = rect.x;
    y[0] = rect.y;
    x[1] = rect.x + rect.width;
    y[1] = rect.y;
    x[2] = rect.x + rect.width;
    y[2] = rect.y + rect.height;
    x[3] = rect.x;
    y[3] = rect.y + rect.height;

    Eigen::Matrix <float, 3, Eigen::Dynamic> letterbox_points_matrix (3, 4);
    for( int i = 0; i < 4; i++) {
        letterbox_points_matrix(0, i) = x[i];
        letterbox_points_matrix(1, i) = y[i];
        letterbox_points_matrix(2, i) = 1;
    }

    Eigen::Matrix <float, 3, Eigen::Dynamic> real_matrix = transform_matrix_ * letterbox_points_matrix;

    for (int i = 0; i < 4; i++) {
      x[i] = real_matrix(0, i);
      y[i] = real_matrix(1, i);
    }
    cv::Point up_left(x[0], y[0]);
    cv::Point down_right(x[2], y[2]);
    rect = cv::Rect(up_left, down_right);
  }

  void OpenVINO_rune::preprocess(cv::Mat& img, ov::element::Type type) {
    letterBox(img);
    //用cv::dnn::blobFromImage顺手将将图像转化为RGB格式
    cv::dnn::blobFromImage(img, blob_, 1.0 / 255.0f, target_size_, cv::Scalar(0, 0, 0), true, false);
    //将输入数据复制到输入张量,yolov8的输入尺寸为640x640x3
    input_tensor_ = ov::Tensor(type, { 1, 3, 640, 640 }, blob_.ptr<float>());
    // std::cout<<"6"<<std::endl;
  }

  bool OpenVINO_rune::infer() {
    // std::cout << "enter infer()" << std::endl;
    // std::cout <<"input_tensor_ size: "<<input_tensor_.get_size()<<std::endl;
    // if(input_tensor_.get_size()) {
    //     std::cout<<"empty input tensor!"<<std::endl;
    //     return;
    // }
    ov::InferRequest infer_request = compiled_model_->create_infer_request();
    infer_request.set_input_tensor(input_tensor_);
    // std::cout << "infer request set input tensor done" << std::endl;
    infer_request.infer();
    // std::cout << "infer done" << std::endl;
    ov::Tensor output_tensor = infer_request.get_output_tensor();
    ov::Shape output_shape = output_tensor.get_shape();
    output_buffer_ = cv::Mat(output_shape[1], output_shape[2], CV_32FC1, output_tensor.data());

    // 判断是否为空
    if(output_buffer_.empty()){
      return false;
    }
    return true;
  }

  PosePoints OpenVINO_rune::postprocess() {
    std::vector<PosePoints> points_info;
    if(!generateCandidates(points_info, output_buffer_, 0.5)) {
      throw std::runtime_error("No candidates generated!");
      return {};
    }

    PosePoints result = nms(points_info);
    transform_points_letbox_2_realimg(result.keypoints);
    transform_points_letbox_2_realimg(result.box);
    return result;
  }

  PosePoints OpenVINO_rune::detect(cv::Mat img) {
  //   const auto now_stamp = std::chrono::high_resolution_clock::now();
  //   std::cout << "dt: " << std::chrono::duration_cast<std::chrono::duration<double>>(now_stamp - last_stamp_).count();
  //   last_stamp_ = now_stamp;
    
    if(img.empty()) {
        std::cout<<"empty image!"<<std::endl;
        return {};
    }
    preprocess(img, ov::element::f32);
    bool infer_success = infer();
    if(infer_success){
      return postprocess();
    }
    else {
      throw std::runtime_error("OpenVINO inference failed!");
      return {};
    }
  }

  cv::Mat OpenVINO_rune::draw_pose(cv::Mat& img, PosePoints& points_info) {
    // std::cout<<"enter draw_pose()"<<std::endl;
    cv::rectangle(img, points_info.box, cv::Scalar(0, 255, 0), 2);
    for (int i = 0; i < NUM_KEYPOINTS_out; i++) {
      cv::circle(img, points_info.keypoints[i], 4, cv::Scalar(255, 0, 0), -1);
      cv::putText(img, std::to_string(i), points_info.keypoints[i], cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(255, 0, 0), 1);
    }
    return img;
  }

  float OpenVINO_rune::CrossMultplication(Eigen::Vector2f v1,Eigen::Vector2f v2) {
    return v1.x()*v2.y() - v1.y()*v2.x();
  }

}// namespace rune