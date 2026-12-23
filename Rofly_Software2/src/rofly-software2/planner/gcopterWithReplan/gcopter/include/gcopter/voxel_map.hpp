/*
    MIT License

    Copyright (c) 2021 Zhepei Wang (wangzhepei@live.com)

    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.
*/

#ifndef VOXEL_MAP_HPP
#define VOXEL_MAP_HPP

#include "voxel_dilater.hpp"
#include <memory>
#include <sys/types.h>
#include <vector>
#include <Eigen/Eigen>
#include <cfloat> // For DBL_MAX
#include <iostream>

#include "raycast.h"

namespace voxel_map
{

    constexpr uint8_t Unoccupied = 0;
    constexpr uint8_t Occupied = 1;
    constexpr uint8_t Dilated = 2;

    class VoxelMap
    {

    public:
        VoxelMap() = default;
        VoxelMap(const Eigen::Vector3i &size,
                 const Eigen::Vector3d &origin,
                 const double &voxScale)
            : mapSize(size),
              o(origin),
              scale(voxScale),
              voxNum(mapSize.prod()),
              step(1, mapSize(0), mapSize(1) * mapSize(0)),
              oc(o + Eigen::Vector3d::Constant(0.5 * scale)),
              m(o + mapSize.cast<double>() * scale),
              bounds((mapSize.array() - 1) * step.array()),
              stepScale(step.cast<double>().cwiseInverse() * scale),
              voxels(voxNum, Unoccupied) { }

    private:
        Eigen::Vector3i mapSize;
        // 最小值位置
        Eigen::Vector3d o;
        // 栅格大小
        double scale;
        // 栅格数（总数）
        int voxNum;
        // 1 x x*y
        Eigen::Vector3i step;
        // 起点栅格的中心
        Eigen::Vector3d oc;
        // 最大值位置
        Eigen::Vector3d m;
        // 存储了在使用线性索引时各维度可迭代的最大偏移量，用于在三重循环中确定 x、y、z 遍历的上限。
        Eigen::Vector3i bounds;
        // 是一个与坐标索引转换相关的缩放比例向量，用来将体素的线性下标转换回实际空间尺度。它由 (1 / step(0), 1 / step(1), 1 / step(2)) * scale 得到，用于在计算表面坐标或查询坐标时，将索引坐标映射到真实空间坐标。
        Eigen::Vector3d stepScale;
        std::vector<uint8_t> voxels;
        std::vector<Eigen::Vector3i> surf;

    public:
        inline Eigen::Vector3i getSize(void) const
        {
            return mapSize;
        }

        inline double getScale(void) const
        {
            return scale;
        }

        inline Eigen::Vector3d getOrigin(void) const
        {
            return o;
        }

        inline Eigen::Vector3d getCorner(void) const
        {
            return m;
        }

        inline const std::vector<uint8_t> &getVoxels(void) const
        {
            return voxels;
        }

        inline void setOccupied(const Eigen::Vector3d &pos)
        {
            const Eigen::Vector3i id = ((pos - o) / scale).cast<int>();
            if (id(0) >= 0 && id(1) >= 0 && id(2) >= 0 &&
                id(0) < mapSize(0) && id(1) < mapSize(1) && id(2) < mapSize(2))
            {
                voxels[id.dot(step)] = Occupied;
            }
        }

        inline void setOccupied(const Eigen::Vector3i &id)
        {
            if (id(0) >= 0 && id(1) >= 0 && id(2) >= 0 &&
                id(0) < mapSize(0) && id(1) < mapSize(1) && id(2) < mapSize(2))
            {
                voxels[id.dot(step)] = Occupied;
            }
        }

        inline void dilate(const int &r)
        {
            if (r <= 0)
            {
                return;
            }
            else
            {
                std::vector<Eigen::Vector3i> lvec, cvec;
                lvec.reserve(voxNum);
                cvec.reserve(voxNum);
                int i, j, k, idx;
                bool check;
                for (int x = 0; x <= bounds(0); x++)
                {
                    for (int y = 0; y <= bounds(1); y += step(1))
                    {
                        for (int z = 0; z <= bounds(2); z += step(2))
                        {
                            if (voxels[x + y + z] == Occupied)
                            {
                                VOXEL_DILATER(i, j, k,
                                              x, y, z,
                                              step(1), step(2),
                                              bounds(0), bounds(1), bounds(2),
                                              check, voxels, idx, Dilated, cvec)
                            }
                        }
                    }
                }

                for (int loop = 1; loop < r; loop++)
                {
                    std::swap(cvec, lvec);
                    for (const Eigen::Vector3i &id : lvec)
                    {
                        VOXEL_DILATER(i, j, k,
                                      id(0), id(1), id(2),
                                      step(1), step(2),
                                      bounds(0), bounds(1), bounds(2),
                                      check, voxels, idx, Dilated, cvec)
                    }
                    lvec.clear();
                }

                surf = cvec;
            }
        }

        inline void getSurfInBox(const Eigen::Vector3i &center,
                                 const int &halfWidth,
                                 std::vector<Eigen::Vector3d> &points) const
        {
            for (const Eigen::Vector3i &id : surf)
            {
                if (std::abs(id(0) - center(0)) <= halfWidth &&
                    std::abs(id(1) / step(1) - center(1)) <= halfWidth &&
                    std::abs(id(2) / step(2) - center(2)) <= halfWidth)
                {
                    points.push_back(id.cast<double>().cwiseProduct(stepScale) + oc);
                }
            }

            return;
        }

        inline void getSurf(std::vector<Eigen::Vector3d> &points) const
        {
            points.reserve(surf.size());
            for (const Eigen::Vector3i &id : surf)
            {
                points.push_back(id.cast<double>().cwiseProduct(stepScale) + oc);
            }
            return;
        }

        inline bool query(const Eigen::Vector3d &pos) const
        {
            // ros::Time last_query = ros::Time::now();
            const Eigen::Vector3i id = ((pos - o) / scale).cast<int>();
            if (id(0) >= 0 && id(1) >= 0 && id(2) >= 0 &&
                id(0) < mapSize(0) && id(1) < mapSize(1) && id(2) < mapSize(2))
            {
                // std::cout << "query() duration: " << (ros::Time::now() - last_query).toNSec() << std::endl;
                return voxels[id.dot(step)];
            }
            else
            {
                // std::cout << "query() duration: " << (ros::Time::now() - last_query).toNSec() << std::endl;
                return true;
            }
        }
        bool isSegmentValid(const Eigen::Vector3d &p0, const Eigen::Vector3d &p1, double max_dist = DBL_MAX) const
            {
            static const double resolution_ = this->getScale();
            Eigen::Vector3d dp = p1 - p0;
            double dist = dp.norm();
            if (dist > max_dist)
            {
                return false;
            }
            plan_env::RayCaster raycaster;
            bool need_ray = raycaster.setInput(p0 / resolution_, p1 / resolution_); //(ray start, ray end)
            if (!need_ray)
                return true;
            Eigen::Vector3d half = Eigen::Vector3d(0.1, 0.1, 0.1);
            Eigen::Vector3d ray_pt;
            if (!raycaster.step(ray_pt)) // skip the ray start point
                return true;
            while (raycaster.step(ray_pt))
            {
                // Eigen::Vector3d tmp = (ray_pt + half) * resolution_;
                Eigen::Vector3d tmp = (ray_pt + half)*resolution_;
                
                if (this->query(tmp))
                {
                return false;
                }
            }
            return true;
            }

        inline bool query(const Eigen::Vector3i &id) const
        {
            if (id(0) >= 0 && id(1) >= 0 && id(2) >= 0 &&
                id(0) < mapSize(0) && id(1) < mapSize(1) && id(2) < mapSize(2))
            {
                return voxels[id.dot(step)];
            }
            else
            {
                return true;// out of bounds set true
            }
        }

        inline Eigen::Vector3d posI2D(const Eigen::Vector3i &id) const
        {
            return id.cast<double>() * scale + oc;
        }

        inline Eigen::Vector3i posD2I(const Eigen::Vector3d &pos) const
        {
            return ((pos - o) / scale).cast<int>();
        }

        // new ADD
        inline void setOrigin(const Eigen::Vector3d &pos)
        {
            o = pos;
            oc = o + Eigen::Vector3d::Constant(0.5 * scale);
            m = o + mapSize.cast<double>() * scale;
        }

        inline void renewVoxels()
        {
            voxels = std::vector<uint8_t>(voxNum, Unoccupied);
        }

        inline bool isInMap(const Eigen::Vector3d &pos)
        {
            return (pos(0) >= o(0) && pos(0) <= m(0) &&
                    pos(1) >= o(1) && pos(1) <= m(1) &&
                    pos(2) >= o(2) && pos(2) <= m(2));
        }

        inline Eigen::Vector3d getRayIntersectsCube(const Eigen::Vector3d &p0,
                                                    const Eigen::Vector3d &p1)
        {
            Eigen::Vector3d d = p1 - p0;
            double t_min[3], t_max[3];
        
            for (int i = 0; i < 3; ++i) {
                if (d[i] == 0.0) {
                    // 线段在该轴无变化，设置为无限范围
                    t_min[i] = -std::numeric_limits<double>::infinity();
                    t_max[i] = std::numeric_limits<double>::infinity();
                } else {
                    double t0 = (o[i] - p0[i]) / d[i];
                    double t1 = (m[i] - p0[i]) / d[i];
                    t_min[i] = std::min(t0, t1);
                    t_max[i] = std::max(t0, t1);
                }
            }
        
            // 计算整体进入和退出时间
            double t_enter = std::max({t_min[0], t_min[1], t_min[2]});
            double t_exit = std::min({t_max[0], t_max[1], t_max[2]});
        
            // 确保线段与立方体相交且交点在线段范围内
            if (t_exit < 0 || t_enter > t_exit) {
                // 根据题意，p0在内部，p1在外部，应始终相交，此处处理异常情况
                return p1; // 可选：抛出异常或返回特定值
            }
        
            // 计算交点，t_exit应在[0,1]之间
            double t = std::max(0.0, std::min(t_exit, 1.0));
            return p0 + d * t;
        }

        inline void printMapState(){
            std::cout<<"-----------------Map State-----------------"<<std::endl;
            std::cout<<"voxNum: "<<voxNum<<std::endl;
            std::cout<<"step: "<<step.transpose()<<std::endl;
            std::cout<<"oc: "<<oc.transpose()<<std::endl;
            std::cout<<"bounds: "<<bounds.transpose()<<std::endl;
            std::cout<<"stepScale: "<<stepScale.transpose()<<std::endl;
            std::cout<<"m: "<<m.transpose()<<std::endl;
            std::cout<<"o: "<<o.transpose()<<std::endl;
            std::cout<<"scale: "<<scale<<std::endl;
            std::cout<<"mapSize: "<<mapSize.transpose()<<std::endl;
        }
    };
}

#endif
