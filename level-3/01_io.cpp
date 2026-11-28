#include <pcl/common/common.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <iostream>
#include <string>

#include "pcl_basic/path.hpp"

int main(int argc, char** argv) {
  const std::string path = (argc > 1) ? argv[1] : dataPath("demo_room.pcd");

  // 读文件。pcl::io::loadPCDFile 返回负数就是没读成功，
  // 最常见的原因是路径不对，或者 pcd 里存的点类型不是 PointXYZI。
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
  if (pcl::io::loadPCDFile<pcl::PointXYZI>(path, *cloud) == -1) {
    std::cerr << "读不了 " << path << "，看看文件在不在\n";
    return 1;
  }

  // ---- TODO 1 -------------------------------------------------------------
std::cout<<"点数  :"<<cloud->size()<<"\n";
std::cout<<"width  :"<<cloud->width<<"\n";
std::cout<<"height  :"<<cloud->height<<"\n";
std::cout<<"is_dense  :"<<cloud->is_dense<<"\n";
  //
  // 目标输出类似这样：
  //   点数     : 112400
  //   width    : 112400
  //   height   : 1
  //   is_dense : 
  // -------------------------------------------------------------------------

  // ---- TODO 2 -------------------------------------------------------------
pcl::PointXYZI min_pt;
pcl::PointXYZI max_pt;
pcl::getMinMax3D(*cloud,min_pt,max_pt);
std::cout<<"包围盒 x["<<min_pt.x<<","<<max_pt.x<<"]"
         <<"y["<<min_pt.y<<","<<max_pt.y<<"]"
         <<"z["<<min_pt.z<<","<<max_pt.z<<"]";
 
 // 求三个轴上的最小 / 最大坐标，打印包围盒。
  //
  // 目标输出类似这样：
  //   包围盒 x [-0.015, 8.015]  y [-0.015, 6.017]  z [-0.015, 2.611]
  
  // -------------------------------------------------------------------------

  // ---- TODO 3 -------------------------------------------------------------
const pcl::PointXYZI& p0 = cloud->points[0];
std::cout << "第 0 个点 (" << p0.x << ", " << p0.y << ", " << p0.z  << ")  intensity " << p0.intensity << "\n";
  // 目标输出类似这样：
  //   第 0 个点 (0.008, -0.004, 0.00006)  intensity 33.3
 
  // -------------------------------------------------------------------------

  // ---- TODO 4 -------------------------------------------------------------
const std::string out =outPath("01_copy.pcd");
if(pcl::io::savePCDFileBinary(out,*cloud)<0){
  std::cerr<<"保存失败:"<<out<<"\n"; // 把点云原样存成 out/01_copy.pcd，二进制格式。
  return 1;//
  }
std::cout<<"存到"<<out<<"\n";
// 目标输出类似这样：
  //   存到 /.../out/01_copy.pcd
  
  // -------------------------------------------------------------------------
  return 0;
}
