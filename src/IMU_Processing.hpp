#include <cmath>
#include <math.h>
#include <deque>
#include <mutex>
#include <thread>
#include <fstream>
#include <csignal>
#include <so3_math.h>
#include <Eigen/Eigen>
#include <common_lib.h>
#include <pcl/common/io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <condition_variable>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "use-ikfom.hpp"

/// *************Preconfiguration

#define MAX_INI_COUNT (10)

const bool time_list(const PointType &x, const PointType &y) {return (x.curvature < y.curvature);};

/// *************IMU Process and undistortion
class ImuProcess
{
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  ~ImuProcess();
  
  void Reset();
  // void Reset(double start_timestamp, const sensor_msgs::ImuConstPtr &lastimu);
  void Reset(double start_timestamp, const sensor_msgs::msg::Imu::ConstSharedPtr &lastimu);
  void set_extrinsic(const V3D &transl, const M3D &rot);
  void set_extrinsic(const V3D &transl);
  void set_extrinsic(const MD(4,4) &T);
  void set_gyr_cov(const V3D &scaler);
  void set_acc_cov(const V3D &scaler);
  // 0 preserves upstream gravity-based normalization; >0 is explicit input-to-SI scale.
  void set_acceleration_scale(double scale) { acceleration_scale_=scale; }
  void set_gyr_bias_cov(const V3D &b_g);
  void set_acc_bias_cov(const V3D &b_a);
  Eigen::Matrix<double, 12, 12> Q;
  enum class Result { Initializing, Ready, Invalid };
  Result Process(const MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, PointCloudXYZI::Ptr pcl_un_, double max_gap);

  ofstream fout_imu;
  V3D cov_acc;
  V3D cov_gyr;
  V3D cov_acc_scale;
  V3D cov_gyr_scale;
  V3D cov_bias_gyr;
  V3D cov_bias_acc;
  double first_lidar_time;

 private:
  bool IMU_init(const MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, int &N);
  bool UndistortPcl(const MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, PointCloudXYZI &pcl_in_out, double max_gap);

  PointCloudXYZI::Ptr cur_pcl_un_;
  // sensor_msgs::ImuConstPtr last_imu_;
  sensor_msgs::msg::Imu::ConstSharedPtr last_imu_;
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> v_imu_;
  vector<Pose6D> IMUpose;
  vector<M3D>    v_rot_pcl_;
  M3D Lidar_R_wrt_IMU;
  V3D Lidar_T_wrt_IMU;
  V3D mean_acc;
  V3D mean_gyr;
  V3D angvel_last;
  V3D acc_s_last;
  double start_timestamp_;
  double last_lidar_end_time_ = -1.0;
  double acceleration_scale_ = 0.0;
  int    init_iter_num = 1;
  bool   b_first_frame_ = true;
  bool   imu_need_init_ = true;
};

ImuProcess::ImuProcess()
    : b_first_frame_(true), imu_need_init_(true), start_timestamp_(-1)
{
  init_iter_num = 1;
  Q = process_noise_cov();
  cov_acc       = V3D(0.1, 0.1, 0.1);
  cov_gyr       = V3D(0.1, 0.1, 0.1);
  cov_bias_gyr  = V3D(0.0001, 0.0001, 0.0001);
  cov_bias_acc  = V3D(0.0001, 0.0001, 0.0001);
  mean_acc      = V3D(0, 0, -1.0);
  mean_gyr      = V3D(0, 0, 0);
  angvel_last     = Zero3d;
  acc_s_last = Zero3d;
  Lidar_T_wrt_IMU = Zero3d;
  Lidar_R_wrt_IMU = Eye3d;
  last_imu_.reset(new sensor_msgs::msg::Imu());
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset() 
{
  // ROS_WARN("Reset ImuProcess");
  mean_acc      = V3D(0, 0, -1.0);
  mean_gyr      = V3D(0, 0, 0);
  angvel_last       = Zero3d;
  acc_s_last = Zero3d;
  last_lidar_end_time_ = -1.0;
  imu_need_init_    = true;
  start_timestamp_  = -1;
  init_iter_num     = 1;
  v_imu_.clear();
  IMUpose.clear();
  last_imu_.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

void ImuProcess::set_extrinsic(const MD(4,4) &T)
{
  Lidar_T_wrt_IMU = T.block<3,1>(0,3);
  Lidar_R_wrt_IMU = T.block<3,3>(0,0);
}

void ImuProcess::set_extrinsic(const V3D &transl)
{
  Lidar_T_wrt_IMU = transl;
  Lidar_R_wrt_IMU.setIdentity();
}

void ImuProcess::set_extrinsic(const V3D &transl, const M3D &rot)
{
  Lidar_T_wrt_IMU = transl;
  Lidar_R_wrt_IMU = rot;
}

void ImuProcess::set_gyr_cov(const V3D &scaler)
{
  cov_gyr_scale = scaler;
}

void ImuProcess::set_acc_cov(const V3D &scaler)
{
  cov_acc_scale = scaler;
}

void ImuProcess::set_gyr_bias_cov(const V3D &b_g)
{
  cov_bias_gyr = b_g;
}

void ImuProcess::set_acc_bias_cov(const V3D &b_a)
{
  cov_bias_acc = b_a;
}

bool ImuProcess::IMU_init(const MeasureGroup &meas, esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state, int &N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  
  V3D cur_acc, cur_gyr;
  
  if (b_first_frame_)
  {
    Reset();
    N = 1;
    b_first_frame_ = false;
    const auto &imu_acc = meas.imu.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu.front()->angular_velocity;
    mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    first_lidar_time = meas.lidar_beg_time;
  }

  for (const auto &imu : meas.imu)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc      += (cur_acc - mean_acc) / N;
    mean_gyr      += (cur_gyr - mean_gyr) / N;

    cov_acc = cov_acc * (N - 1.0) / N + (cur_acc - mean_acc).cwiseProduct(cur_acc - mean_acc) * (N - 1.0) / (N * N);
    cov_gyr = cov_gyr * (N - 1.0) / N + (cur_gyr - mean_gyr).cwiseProduct(cur_gyr - mean_gyr) * (N - 1.0) / (N * N);

    // cout<<"acc norm: "<<cur_acc.norm()<<" "<<mean_acc.norm()<<endl;

    N ++;
  }
  if (!mean_acc.allFinite() || !mean_gyr.allFinite() || !(mean_acc.norm() > 1e-6)) return false;
  state_ikfom init_state = kf_state.get_x();
  init_state.grav = S2(- mean_acc / mean_acc.norm() * G_m_s2);
  
  //state_inout.rot = Eye3d; // Exp(mean_acc.cross(V3D(0, 0, -1 / scale_gravity)));
  init_state.bg  = mean_gyr;
  init_state.offset_T_L_I = Lidar_T_wrt_IMU;
  init_state.offset_R_L_I = Lidar_R_wrt_IMU;
  kf_state.change_x(init_state);

  esekfom::esekf<state_ikfom, 12, input_ikfom>::cov init_P = kf_state.get_P();
  init_P.setIdentity();
  init_P(6,6) = init_P(7,7) = init_P(8,8) = 0.00001;
  init_P(9,9) = init_P(10,10) = init_P(11,11) = 0.00001;
  init_P(15,15) = init_P(16,16) = init_P(17,17) = 0.0001;
  init_P(18,18) = init_P(19,19) = init_P(20,20) = 0.001;
  init_P(21,21) = init_P(22,22) = 0.00001; 
  kf_state.change_P(init_P);
  last_imu_ = meas.imu.back();
  return true;
}

// Propagate exactly from previous frame end to current frame end, using
// piecewise-linear raw IMU interpolation. Deskew from the propagated knots.
bool ImuProcess::UndistortPcl(const MeasureGroup &meas,
    esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state,
    PointCloudXYZI &pcl_out, double max_gap)
{
  const double begin = last_lidar_end_time_, end = meas.lidar_end_time;
  const double scan_begin = meas.lidar_beg_time;
  constexpr double tol = 1e-6; // double epoch seconds / float millisecond point offsets
  if (!last_imu_ || !meas.right_imu || meas.imu.empty() ||
      !(end > begin && end > scan_begin && scan_begin >= begin-tol) ||
      !(std::isfinite(mean_acc.norm()) && mean_acc.norm() > 1e-6)) return false;

  auto raw = meas.imu;
  raw.push_front(last_imu_);
  raw.push_back(meas.right_imu);
  auto stamp = [](const sensor_msgs::msg::Imu::ConstSharedPtr &m) {
    return get_time_sec(m->header.stamp);
  };
  if (stamp(raw.front()) > begin || stamp(raw.back()) < end) return false;
  for (size_t i=1;i<raw.size();++i)
  {
    const double dt = stamp(raw[i])-stamp(raw[i-1]);
    if (!(dt>0 && dt<=max_gap)) return false;
  }
  pcl_out = *meas.lidar;
  for (const auto &p : pcl_out.points)
  {
    const double t = scan_begin+double(p.curvature)*1e-3;
    if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
          std::isfinite(t) && t>=scan_begin-tol && t>=begin-tol && t<=end+tol))
      { pcl_out.clear(); return false; }
  }
  if (pcl_out.empty()) return false;
  std::sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);

  state_ikfom prior = kf_state.get_x();
  auto prior_cov = kf_state.get_P();
  auto fail = [&]() {
    kf_state.change_x(prior); kf_state.change_P(prior_cov);
    pcl_out.clear(); return false;
  };
  const double scale = acceleration_scale_>0 ? acceleration_scale_ : G_m_s2/mean_acc.norm();
  Q.block<3,3>(0,0).diagonal() = cov_gyr;
  Q.block<3,3>(3,3).diagonal() = cov_acc;
  Q.block<3,3>(6,6).diagonal() = cov_bias_gyr;
  Q.block<3,3>(9,9).diagonal() = cov_bias_acc;

  IMUpose.clear();
  auto append_knot = [&](double t, const state_ikfom &x) {
    IMUpose.push_back(set_pose6d(t-scan_begin, Zero3d, Zero3d,
                                  x.vel, x.pos, x.rot.toRotationMatrix()));
  };
  append_knot(begin, prior);
  double reached = begin;
  for (size_t i=1;i<raw.size();++i)
  {
    const double t0 = stamp(raw[i-1]), t1 = stamp(raw[i]);
    const double a = std::max(begin,t0), b = std::min(end,t1);
    if (!(b>a)) continue;
    const double alpha = ((a-t0)+(b-t0))/(2*(t1-t0));
    const auto &m0=*raw[i-1], &m1=*raw[i];
    const V3D w0(m0.angular_velocity.x,m0.angular_velocity.y,m0.angular_velocity.z);
    const V3D w1(m1.angular_velocity.x,m1.angular_velocity.y,m1.angular_velocity.z);
    const V3D a0(m0.linear_acceleration.x,m0.linear_acceleration.y,m0.linear_acceleration.z);
    const V3D a1(m1.linear_acceleration.x,m1.linear_acceleration.y,m1.linear_acceleration.z);
    input_ikfom in;
    const V3D w_mean = (1-alpha)*w0+alpha*w1;
    const V3D a_mean = scale*((1-alpha)*a0+alpha*a1);
    in.gyro = w_mean;
    in.acc = a_mean;
    double dt = b-a;
    kf_state.predict(dt,Q,in);
    const state_ikfom x = kf_state.get_x();
    if (!x.pos.allFinite() || !x.vel.allFinite() ||
        !x.rot.coeffs().allFinite() || !kf_state.get_P().allFinite()) return fail();
    append_knot(b,x);
    reached = b;
  }
  if (IMUpose.size()<2 || std::abs(reached-end)>tol) return fail();

  const state_ikfom x_end = kf_state.get_x();
  // Pose interpolation uses the actual integration knots, rather than a
  // second inconsistent extrapolation. Each point is transformed once.
  size_t k=IMUpose.size()-1, cached_k=IMUpose.size();
  Eigen::Quaterniond qh=Eigen::Quaterniond::Identity(), qz=qh;
  V3D ph=V3D::Zero(), pz=ph;
  double interval=0.0;
  for (size_t j=pcl_out.size();j>0;--j)
  {
    auto &p = pcl_out.points[j-1];
    const double t = double(p.curvature)*1e-3;
    while(k>1 && t<IMUpose[k-1].offset_time) --k;
    const auto &h=IMUpose[k-1], &z=IMUpose[k];
    if (cached_k!=k) {
      interval = z.offset_time-h.offset_time;
      if (!(interval>0)) return fail();
      M3D Rh,Rz;
      Rh << MAT_FROM_ARRAY(h.rot);
      Rz << MAT_FROM_ARRAY(z.rot);
      qh=Eigen::Quaterniond(Rh); qz=Eigen::Quaterniond(Rz);
      ph << VEC_FROM_ARRAY(h.pos); pz << VEC_FROM_ARRAY(z.pos);
      cached_k=k;
    }
    const double alpha=std::max(0.0,std::min(1.0,(t-h.offset_time)/interval));
    const Eigen::Quaterniond q = qh.slerp(alpha,qz);
    const V3D pt=(1-alpha)*ph+alpha*pz;
    const V3D pl(p.x,p.y,p.z);
    const V3D transformed = x_end.offset_R_L_I.conjugate() *
      (x_end.rot.conjugate() * (q*(x_end.offset_R_L_I*pl+x_end.offset_T_L_I)+pt-x_end.pos)
       -x_end.offset_T_L_I);
    if (!transformed.allFinite()) return fail();
    p.x=transformed.x(); p.y=transformed.y(); p.z=transformed.z();
  }
  last_imu_ = meas.imu.back();
  last_lidar_end_time_ = end;
  return true;
}

ImuProcess::Result ImuProcess::Process(const MeasureGroup &meas,
    esekfom::esekf<state_ikfom, 12, input_ikfom> &kf_state,
    PointCloudXYZI::Ptr output, double max_gap)
{
  if (!output) return Result::Invalid;
  output->clear();
  if (!meas.lidar || meas.lidar->empty() || meas.imu.empty() || !meas.right_imu)
    return Result::Invalid;

  if (imu_need_init_)
  {
    // Upstream initialization assumes a stationary sensor. The initialized
    // nominal state is referenced to this frame's end under that assumption.
    if (!IMU_init(meas,kf_state,init_iter_num)) return Result::Invalid;
    last_lidar_end_time_ = meas.lidar_end_time;
    if (init_iter_num > MAX_INI_COUNT)
    {
      imu_need_init_ = false;
      cov_acc = cov_acc_scale;
      cov_gyr = cov_gyr_scale;
      std::cout << "IMU Initial Done (stationary assumption)" << std::endl;
    }
    return Result::Initializing;
  }
  return UndistortPcl(meas,kf_state,*output,max_gap) ? Result::Ready : Result::Invalid;
}
