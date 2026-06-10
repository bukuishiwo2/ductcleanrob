/*
Copyright (c) 2010-2016, Mathieu Labbe - IntRoLab - Universite de Sherbrooke
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of the Universite de Sherbrooke nor the
      names of its contributors may be used to endorse or promote products
      derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#ifndef CORELIB_INCLUDE_RTABMAP_CORE_IMPL_LOCALMAP_HPP_
#define CORELIB_INCLUDE_RTABMAP_CORE_IMPL_LOCALMAP_HPP_

#include <rtabmap/core/util3d_mapping.h>
#include <rtabmap/core/util3d_transforms.h>
#include <rtabmap/utilite/ULogger.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>

namespace rtabmap {

template<typename PointT>
typename pcl::PointCloud<PointT>::Ptr LocalGridMaker::segmentCloud(
		const typename pcl::PointCloud<PointT>::Ptr & cloudIn,
		const pcl::IndicesPtr & indicesIn,
		const Transform & pose,
		const cv::Point3f & viewPoint,
		pcl::IndicesPtr & groundIndices,
		pcl::IndicesPtr & obstaclesIndices,
		pcl::IndicesPtr * flatObstacles) const
{
	groundIndices.reset(new std::vector<int>);
	obstaclesIndices.reset(new std::vector<int>);
	if(flatObstacles)
	{
		flatObstacles->reset(new std::vector<int>);
	}

	typename pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
	pcl::IndicesPtr indices(new std::vector<int>);

	if(preVoxelFiltering_)
	{
		// voxelize to grid cell size
		cloud = util3d::voxelize(cloudIn, indicesIn, cellSize_);

		indices->resize(cloud->size());
		for(unsigned int i=0; i<indices->size(); ++i)
		{
			indices->at(i) = i;
		}
	}
	else
	{
		cloud = cloudIn;
		if(indicesIn->empty() && cloud->is_dense)
		{
			indices->resize(cloud->size());
			for(unsigned int i=0; i<indices->size(); ++i)
			{
				indices->at(i) = i;
			}
		}
		else
		{
			indices = indicesIn;
		}
	}

	// add pose rotation without yaw
	float roll, pitch, yaw;
	pose.getEulerAngles(roll, pitch, yaw);
	UDEBUG("node.getPose()=%s projMapFrame_=%d", pose.prettyPrint().c_str(), projMapFrame_?1:0);
	cloud = util3d::transformPointCloud(cloud, Transform(0,0, projMapFrame_?pose.z():0, roll, pitch, 0));

	// filter footprint
	if(footprintLength_ > 0.0f || footprintWidth_ > 0.0f || footprintHeight_ > 0.0f)
	{
		indices = util3d::cropBox(
				cloud,
				indices,
				Eigen::Vector4f(
						footprintLength_>0.0f?-footprintLength_/2.0f:std::numeric_limits<int>::min(),
						footprintWidth_>0.0f&&footprintLength_>0.0f?-footprintWidth_/2.0f:std::numeric_limits<int>::min(),
						0,
						1),
				Eigen::Vector4f(
						footprintLength_>0.0f?footprintLength_/2.0f:std::numeric_limits<int>::max(),
						footprintWidth_>0.0f&&footprintLength_>0.0f?footprintWidth_/2.0f:std::numeric_limits<int>::max(),
						footprintHeight_>0.0f&&footprintLength_>0.0f&&footprintWidth_>0.0f?footprintHeight_:std::numeric_limits<int>::max(),
						1),
				Transform::getIdentity(),
				true);
	}

	// filter ground/obstacles zone
	if(minGroundHeight_ != 0.0f || maxObstacleHeight_ != 0.0f)
	{
		indices = util3d::passThrough(cloud, indices, "z",
				minGroundHeight_!=0.0f?minGroundHeight_:std::numeric_limits<int>::min(),
				maxObstacleHeight_>0.0f?maxObstacleHeight_:std::numeric_limits<int>::max());
		UDEBUG("indices after max obstacles height filtering = %d", (int)indices->size());
	}

	if(indices->size())
	{
		if(normalsSegmentation_ && !groundIsObstacle_)
		{
			UDEBUG("normalKSearch=%d", normalKSearch_);
			UDEBUG("maxGroundAngle=%f", maxGroundAngle_);
			UDEBUG("Cluster radius=%f", clusterRadius_);
			UDEBUG("flatObstaclesDetected=%d", flatObstaclesDetected_?1:0);
			UDEBUG("maxGroundHeight=%f", maxGroundHeight_);
			UDEBUG("groundNormalsUp=%f", groundNormalsUp_);
			util3d::segmentObstaclesFromGround<PointT>(
					cloud,
					indices,
					groundIndices,
					obstaclesIndices,
					normalKSearch_,
					maxGroundAngle_,
					clusterRadius_,
					minClusterSize_,
					flatObstaclesDetected_,
					maxGroundHeight_,
					flatObstacles,
					Eigen::Vector4f(viewPoint.x, viewPoint.y, viewPoint.z+(projMapFrame_?pose.z():0), 1),
					groundNormalsUp_);
			UDEBUG("viewPoint=%f,%f,%f", viewPoint.x, viewPoint.y, viewPoint.z+(projMapFrame_?pose.z():0));
			//UWARN("Saving ground.pcd and obstacles.pcd");
			//pcl::io::savePCDFile("ground.pcd", *cloud, *groundIndices);
			//pcl::io::savePCDFile("obstacles.pcd", *cloud, *obstaclesIndices);
		}
		else
		{
			UDEBUG("");
			// passthrough filter
			groundIndices = rtabmap::util3d::passThrough(cloud, indices, "z",
					minGroundHeight_!=0.0f?minGroundHeight_:std::numeric_limits<int>::min(),
					maxGroundHeight_!=0.0f?maxGroundHeight_:std::numeric_limits<int>::max());

			pcl::IndicesPtr notObstacles = groundIndices;
			if(indices->size())
			{
				notObstacles = util3d::extractIndices(cloud, indices, true);
				notObstacles = util3d::concatenate(notObstacles, groundIndices);
			}
			obstaclesIndices = rtabmap::util3d::extractIndices(cloud, notObstacles, true);
		}

		UDEBUG("groundIndices=%d obstaclesIndices=%d", (int)groundIndices->size(), (int)obstaclesIndices->size());

		// pcl::ExtractIndices<PointT> extract;
		// typename pcl::PointCloud<PointT>::Ptr groundCloud(new pcl::PointCloud<PointT>);
		// extract.setInputCloud(cloud);
		// extract.setIndices(groundIndices);
		// extract.setNegative(false);
		// extract.filter(*groundCloud);

		// if(!groundCloud->empty())
		// {
		// 	float cam_offset_x = 0.21f;       
		// 	float region_min_x_cut = 0.50f;    
		// 	float region_max_x = 1.3f;        
		// 	float region_min_y = -1.0f;
		// 	float region_max_y = 1.0f;

		// 	float fov_deg = 90.0f;
		// 	float half_fov_rad = (fov_deg / 2.0f) * M_PI / 180.0f;

		// 	float min_x = region_max_x;
		// 	float max_x = region_min_x_cut;
		// 	float min_y = region_max_y;
		// 	float max_y = region_min_y;

		// 	std::vector<PointT> roiGroundPoints;
		// 	auto isInFOV = [&](float x, float y){
		// 		float angle = std::fabs(std::atan2(y, x - cam_offset_x));
		// 		return angle <= half_fov_rad;
		// 	};

		// 	for (const auto &pt : groundCloud->points)
		// 	{
		// 		if(pt.x < region_min_x_cut || pt.x > region_max_x) continue;
		// 		if(pt.y < region_min_y || pt.y > region_max_y) continue;
		// 		if(!isInFOV(pt.x, pt.y)) continue;

		// 		roiGroundPoints.push_back(pt);

		// 		if(pt.x < min_x) min_x = pt.x;
		// 		if(pt.x > max_x) max_x = pt.x;
		// 		if(pt.y < min_y) min_y = pt.y;
		// 		if(pt.y > max_y) max_y = pt.y;
		// 	}

		// 	if(min_x > max_x || min_y > max_y)
		// 	{
		// 		min_x = region_min_x_cut;
		// 		max_x = region_max_x;
		// 		min_y = region_min_y;
		// 		max_y = region_max_y;
		// 	}

		// 	int width  = static_cast<int>((max_x - min_x) / cellSize_) + 1;
		// 	int height = static_cast<int>((max_y - min_y) / cellSize_) + 1;

		// 	std::vector<std::vector<int>> grid(height, std::vector<int>(width, 0));
		// 	for (const auto &pt : roiGroundPoints)
		// 	{
		// 		int ix = static_cast<int>((pt.x - min_x) / cellSize_);
		// 		int iy = static_cast<int>((pt.y - min_y) / cellSize_);
		// 		if(ix >= 0 && ix < width && iy >= 0 && iy < height)
		// 			grid[iy][ix] = 1;
		// 	}

		// 	float bucketSize = 0.03f;
		// 	float holeDepthThreshold = 0.02f;
		// 	std::map<int, std::vector<float>> heightBuckets;

		// 	for (const auto &pt : roiGroundPoints)
		// 	{
		// 		int bucketIdx = static_cast<int>((pt.x - min_x) / bucketSize);
		// 		heightBuckets[bucketIdx].push_back(pt.z);
		// 	}

		// 	std::map<int, float> bucketAvgHeight;
		// 	for(const auto & [idx, heights] : heightBuckets)
		// 	{
		// 		float sum = 0.0f;
		// 		for(float h : heights) sum += h;
		// 		bucketAvgHeight[idx] = sum / heights.size();
		// 	}

		// 	std::vector<PointT> pitPoints;
		// 	for(const auto &pt : roiGroundPoints)
		// 	{
		// 		int bucketIdx = static_cast<int>((pt.x - min_x) / bucketSize);
		// 		if(bucketAvgHeight.count(bucketIdx))
		// 		{
		// 			float refZ = bucketAvgHeight[bucketIdx];
		// 			float diff = refZ - pt.z;
		// 			if(diff > holeDepthThreshold)
		// 				pitPoints.push_back(pt);
		// 		}
		// 	}

		// 	for(const auto &pt : pitPoints)
		// 	{
		// 		PointT obstaclePoint;
		// 		obstaclePoint.x = pt.x;
		// 		obstaclePoint.y = pt.y;
		// 		obstaclePoint.z = pt.z + 0.3f;

		// 		cloud->push_back(obstaclePoint);
		// 		obstaclesIndices->push_back((int)cloud->size() - 1);
		// 	}

		// 	std::vector<std::vector<int>> gridDilated = grid;
		// 	const int dx[8] = {1,1,0,-1,-1,-1,0,1};
		// 	const int dy[8] = {0,1,1,1,0,-1,-1,-1};

		// 	for(int r=0; r<height; ++r)
		// 	{
		// 		for(int c=0; c<width; ++c)
		// 		{
		// 			if(grid[r][c] == 1)
		// 			{
		// 				for(int k=0; k<8; ++k)
		// 				{
		// 					int nr = r + dy[k];
		// 					int nc = c + dx[k];
		// 					if(nr >= 0 && nr < height && nc >= 0 && nc < width)
		// 					{
		// 						float cell_x = min_x + nc*cellSize_ + cellSize_/2.0f;
		// 						float cell_y = min_y + nr*cellSize_ + cellSize_/2.0f;
		// 						if(isInFOV(cell_x, cell_y))
		// 							gridDilated[nr][nc] = 1;
		// 					}
		// 				}
		// 			}
		// 		}
		// 	}

		// 	std::vector<std::vector<int>> gridClosed = gridDilated;
		// 	for(int r=0; r<height; ++r)
		// 	{
		// 		for(int c=0; c<width; ++c)
		// 		{
		// 			if(gridDilated[r][c] == 1)
		// 			{
		// 				bool all_neighbors_one = true;
		// 				for(int k=0; k<8; ++k)
		// 				{
		// 					int nr = r + dy[k];
		// 					int nc = c + dx[k];
		// 					if(nr >= 0 && nr < height && nc >= 0 && nc < width)
		// 					{
		// 						float cell_x = min_x + nc*cellSize_ + cellSize_/2.0f;
		// 						float cell_y = min_y + nr*cellSize_ + cellSize_/2.0f;
		// 						if(isInFOV(cell_x, cell_y) && gridDilated[nr][nc] == 0)
		// 						{
		// 							all_neighbors_one = false;
		// 							break;
		// 						}
		// 					}
		// 				}
		// 				if(!all_neighbors_one) gridClosed[r][c] = 0;
		// 			}
		// 		}
		// 	}

		// 	grid = gridClosed;

		// 	std::vector<std::vector<bool>> visited(height, std::vector<bool>(width, false));
		// 	std::vector<std::vector<std::pair<int,int>>> holes;
		// 	const int minHoleCellCount = 40;
		// 	const float minHoleArea = 0.05f;

		// 	for(int r=0; r<height; ++r)
		// 	{
		// 		for(int c=0; c<width; ++c)
		// 		{
		// 			float cell_x = min_x + c*cellSize_ + cellSize_/2.0f;
		// 			float cell_y = min_y + r*cellSize_ + cellSize_/2.0f;
		// 			if(grid[r][c] == 0 && !visited[r][c] && isInFOV(cell_x, cell_y))
		// 			{
		// 				std::vector<std::pair<int,int>> hole_cells;
		// 				std::queue<std::pair<int,int>> q;
		// 				q.push({r,c});
		// 				visited[r][c] = true;

		// 				while(!q.empty())
		// 				{
		// 					auto cell = q.front(); q.pop();
		// 					hole_cells.push_back(cell);

		// 					for(int d=0; d<8; ++d)
		// 					{
		// 						int nr = cell.first + dy[d];
		// 						int nc = cell.second + dx[d];
		// 						if(nr >= 0 && nr < height && nc >= 0 && nc < width)
		// 						{
		// 							float n_x = min_x + nc*cellSize_ + cellSize_/2.0f;
		// 							float n_y = min_y + nr*cellSize_ + cellSize_/2.0f;
		// 							if(grid[nr][nc] == 0 && !visited[nr][nc] && isInFOV(n_x, n_y))
		// 							{
		// 								visited[nr][nc] = true;
		// 								q.push({nr,nc});
		// 							}
		// 						}
		// 					}
		// 				}

		// 				if(hole_cells.size() >= minHoleCellCount)
		// 				{
		// 					float holeArea = hole_cells.size() * cellSize_ * cellSize_;
		// 					if(holeArea > minHoleArea)
		// 						holes.push_back(hole_cells);
		// 				}
		// 			}
		// 		}
		// 	}

		// 	// for(const auto &hole : holes)
		// 	// {
		// 	// 	for(const auto &cell : hole)
		// 	// 	{
		// 	// 		int r = cell.first;
		// 	// 		int c = cell.second;

		// 	// 		float x = min_x + c*cellSize_ + cellSize_/2.0f;
		// 	// 		float y = min_y + r*cellSize_ + cellSize_/2.0f;
		// 	// 		float z = maxGroundHeight_ + 0.2f;

		// 	// 		PointT obstacle_point;
		// 	// 		obstacle_point.x = x;
		// 	// 		obstacle_point.y = y;
		// 	// 		obstacle_point.z = z;

		// 	// 		cloud->push_back(obstacle_point);
		// 	// 		obstaclesIndices->push_back((int)cloud->size() - 1);
		// 	// 	}
		// 	// }
		// 	typename pcl::PointCloud<PointT>::Ptr obstacleCloudTemp(new pcl::PointCloud<PointT>);

		// 	for(const auto &hole : holes)
		// 	{
		// 		for(const auto &cell : hole)
		// 		{
		// 			int r = cell.first;
		// 			int c = cell.second;

		// 			float x = min_x + c*cellSize_ + cellSize_/2.0f;
		// 			float y = min_y + r*cellSize_ + cellSize_/2.0f;
		// 			float z = maxGroundHeight_ + 0.2f;

		// 			PointT obstacle_point;
		// 			obstacle_point.x = x;
		// 			obstacle_point.y = y;
		// 			obstacle_point.z = z;
		// 			obstacleCloudTemp->push_back(obstacle_point);
		// 		}
		// 	}

		// 	if(!obstacleCloudTemp->empty())
		// 	{
		// 		pcl::VoxelGrid<PointT> voxel;
		// 		voxel.setInputCloud(obstacleCloudTemp);
		// 		voxel.setLeafSize(0.01f, 0.01f, 0.01f);

		// 		typename pcl::PointCloud<PointT>::Ptr obstacleCloudFiltered(new pcl::PointCloud<PointT>);
		// 		voxel.filter(*obstacleCloudFiltered);

		// 		for(const auto &pt : obstacleCloudFiltered->points)
		// 		{
		// 			cloud->push_back(pt);
		// 			obstaclesIndices->push_back((int)cloud->size() - 1);
		// 		}
		// 	}
		// }

		// Do radius filtering after voxel filtering ( a lot faster)
		if(noiseFilteringRadius_ > 0.0 && noiseFilteringMinNeighbors_ > 0)
		{
			UDEBUG("Radius filtering (%ld ground %ld obstacles, radius=%f k=%d)",
					groundIndices->size(),
					obstaclesIndices->size()+(flatObstacles?(*flatObstacles)->size():0),
					noiseFilteringRadius_,
					noiseFilteringMinNeighbors_);
			if(groundIndices->size())
			{
				pcl::IndicesPtr farIndices;
				if(rangeMax_!=0)
				{
					// Don't filter points farther than maximum range, in case we want to ray trace empty space
					pcl::IndicesPtr closeIndices;
					rtabmap::util3d::rangeSplitFiltering(cloud, groundIndices, rangeMax_, closeIndices, farIndices);
					groundIndices = closeIndices;
				}
				groundIndices = rtabmap::util3d::radiusFiltering(cloud, groundIndices, noiseFilteringRadius_, noiseFilteringMinNeighbors_);
				if(farIndices.get())
				{
					groundIndices = rtabmap::util3d::concatenate(groundIndices, farIndices);
				}
			}
			if(obstaclesIndices->size())
			{
				pcl::IndicesPtr farIndices;
				if(rangeMax_!=0)
				{
					// Don't filter points farther than maximum range, in case we want to ray trace empty space
					pcl::IndicesPtr closeIndices;
					rtabmap::util3d::rangeSplitFiltering(cloud, obstaclesIndices, rangeMax_, closeIndices, farIndices);
					obstaclesIndices = closeIndices;
				}
				obstaclesIndices = rtabmap::util3d::radiusFiltering(cloud, obstaclesIndices, noiseFilteringRadius_, noiseFilteringMinNeighbors_);
				if(farIndices.get())
				{
					obstaclesIndices = rtabmap::util3d::concatenate(obstaclesIndices, farIndices);
				}
			}
			if(flatObstacles && (*flatObstacles)->size())
			{
				pcl::IndicesPtr farIndices;
				if(rangeMax_!=0)
				{
					// Don't filter points farther than maximum range, in case we want to ray trace empty space
					pcl::IndicesPtr closeIndices;
					rtabmap::util3d::rangeSplitFiltering(cloud, *flatObstacles, rangeMax_, closeIndices, farIndices);
					*flatObstacles = closeIndices;
				}
				*flatObstacles = rtabmap::util3d::radiusFiltering(cloud, *flatObstacles, noiseFilteringRadius_, noiseFilteringMinNeighbors_);
				if(farIndices.get())
				{
					*flatObstacles = rtabmap::util3d::concatenate(*flatObstacles, farIndices);
				}
			}
			UDEBUG("Radius filtering end (%ld ground %ld obstacles)",
					groundIndices->size(),
					obstaclesIndices->size()+(flatObstacles?(*flatObstacles)->size():0));

			if(groundIndices->empty() && obstaclesIndices->empty())
			{
				UWARN("Cloud (with %d points) is empty after noise "
						"filtering. Occupancy grid cannot be "
						"created.",
						(int)cloud->size());

			}
		}
	}
	return cloud;
}

}


#endif /* CORELIB_INCLUDE_RTABMAP_CORE_IMPL_LOCALMAP_HPP_ */
