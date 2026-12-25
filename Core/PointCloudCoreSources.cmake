# Sources of PointCloudCore, listed explicitly per field. Shared by PointCloud/CMakeLists.txt and
# CGApp/blender/PyPointCloud. Add new .cpp files here: nothing globs Core/.
set(POINTCLOUD_CORE_SOURCES
    # Data/
    ${CMAKE_CURRENT_LIST_DIR}/Data/PointSet.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Data/PointSetEdit.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Data/PointSetPick.cpp
    # IO/
    ${CMAKE_CURRENT_LIST_DIR}/IO/PCDFileReader.cpp
    ${CMAKE_CURRENT_LIST_DIR}/IO/PCDFileWriter.cpp
    ${CMAKE_CURRENT_LIST_DIR}/IO/PLYFileReader.cpp
    ${CMAKE_CURRENT_LIST_DIR}/IO/PLYFileWriter.cpp
    ${CMAKE_CURRENT_LIST_DIR}/IO/PointCloudFileLoader.cpp
    ${CMAKE_CURRENT_LIST_DIR}/IO/PointSetFile.cpp
    ${CMAKE_CURRENT_LIST_DIR}/IO/TXTFileReader.cpp
    ${CMAKE_CURRENT_LIST_DIR}/IO/TXTFileWriter.cpp
    # Filter/
    ${CMAKE_CURRENT_LIST_DIR}/Filter/DensityBasedFilter.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Filter/DownSampler.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Filter/PassThroughFilter.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Filter/RadiusOutlierFilter.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Filter/SORFilter.cpp
    # Estimation/
    ${CMAKE_CURRENT_LIST_DIR}/Estimation/BoundaryDetector.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Estimation/CurvatureEstimator.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Estimation/DensityEstimator.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Estimation/FPFHEstimator.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Estimation/NormalEstimator.cpp
    # Segmentation/
    ${CMAKE_CURRENT_LIST_DIR}/Segmentation/DBSCANClustering.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Segmentation/DistanceBasedClustering.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Segmentation/GroundExtractor.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Segmentation/RANSACConeDetector.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Segmentation/RANSACCylinderDetector.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Segmentation/RANSACPlaneDetector.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Segmentation/RANSACSphereDetector.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Segmentation/RegionGrowing.cpp
    # Registration/
    ${CMAKE_CURRENT_LIST_DIR}/Registration/GlobalRegistration.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Registration/ICPRegistration.cpp
    # Surface/
    ${CMAKE_CURRENT_LIST_DIR}/Surface/ConcaveHull2d.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Surface/ConvexHull2d.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Surface/GreedyProjectionMeshGenerator.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Surface/MLSSurface.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Surface/PoissonSurface.cpp
    # Generation/
    ${CMAKE_CURRENT_LIST_DIR}/Generation/PointSetGenerate.cpp
    ${CMAKE_CURRENT_LIST_DIR}/Generation/PrimitiveGenerator.cpp
    # Gaussian/
    ${CMAKE_CURRENT_LIST_DIR}/Gaussian/GSPointCloud.cpp
)
