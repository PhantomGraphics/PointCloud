#include "pch.h"

#include "../Core/Data/PointCloud.h"
#include "../Core/Data/ColoredPointCloud.h"
#include "../Core/Estimation/NormalEstimator.h"
#include <limits>
#include <type_traits>

using namespace Phantom::Math;
using namespace Phantom::PC;

namespace {

// A minimal stand-in for the existing single-point `add()`-style algorithms (NormalEstimator,
// DownSampler, ...) that feedPositions() is meant to work with, so the FeedPositionsTest cases
// don't depend on IPointCloud's own (differently-named) addPosition().
struct RecordingConsumer {
	std::vector<Vector3df> received;
	void add(const Vector3df& position) { received.push_back(position); }
};

} // namespace

TEST(PointCloudTest, EmptySizeIsZero)
{
	PointCloud cloud;
	EXPECT_EQ(0u, cloud.size());
	EXPECT_TRUE(cloud.empty());
}

TEST(PointCloudTest, AddPositionAndGetPosition)
{
	PointCloud cloud;
	cloud.addPosition(Vector3df(1.0f, 2.0f, 3.0f));
	cloud.addPosition(Vector3df(-4.0f, 5.0f, 0.5f));

	ASSERT_EQ(2u, cloud.size());
	EXPECT_FALSE(cloud.empty());
	EXPECT_FLOAT_EQ(1.0f, cloud.getPosition(0).x);
	EXPECT_FLOAT_EQ(5.0f, cloud.getPosition(1).y);
}

TEST(PointCloudTest, ConstructFromExistingPositions)
{
	std::vector<Vector3df> positions = { Vector3df(0, 0, 0), Vector3df(1, 1, 1) };
	PointCloud cloud(positions);

	ASSERT_EQ(2u, cloud.size());
	EXPECT_EQ(2u, cloud.getPositions().size());
}

TEST(PointCloudTest, SetPositionsReplacesArray)
{
	PointCloud cloud;
	cloud.addPosition(Vector3df(0, 0, 0));

	cloud.setPositions({ Vector3df(1, 2, 3), Vector3df(4, 5, 6), Vector3df(7, 8, 9) });

	ASSERT_EQ(3u, cloud.size());
	EXPECT_FLOAT_EQ(4.0f, cloud.getPositions()[1].x);
}

TEST(PointCloudTest, BoundingBoxComesFromIPointCloud)
{
	PointCloud cloud;
	cloud.addPosition(Vector3df(1.0f, 2.0f, 3.0f));
	cloud.addPosition(Vector3df(-4.0f, 5.0f, 0.5f));
	cloud.addPosition(Vector3df(2.5f, -1.0f, 10.0f));

	const auto bb = cloud.getBoundingBox();
	EXPECT_FLOAT_EQ(-4.0f, bb.getMin().x);
	EXPECT_FLOAT_EQ(-1.0f, bb.getMin().y);
	EXPECT_FLOAT_EQ(0.5f, bb.getMin().z);
	EXPECT_FLOAT_EQ(2.5f, bb.getMax().x);
	EXPECT_FLOAT_EQ(5.0f, bb.getMax().y);
	EXPECT_FLOAT_EQ(10.0f, bb.getMax().z);
}

TEST(PointCloudTest, IsUsableAsIPointCloud)
{
	PointCloud cloud;
	cloud.addPosition(Vector3df(1.0f, 0.0f, 0.0f));

	IPointCloud& asInterface = cloud;
	EXPECT_EQ(1u, asInterface.size());
	EXPECT_FLOAT_EQ(1.0f, asInterface.getPosition(0).x);

	asInterface.addPosition(Vector3df(9.0f, 0.0f, 0.0f));
	EXPECT_EQ(2u, cloud.size());

	asInterface.setPositions({ Vector3df(3.0f, 0.0f, 0.0f) });
	EXPECT_EQ(1u, cloud.size());
	EXPECT_FLOAT_EQ(3.0f, cloud.getPosition(0).x);
}

TEST(ColoredPointCloudTest, EmptySizeIsZero)
{
	ColoredPointCloud cloud;
	EXPECT_EQ(0u, cloud.size());
	EXPECT_TRUE(cloud.empty());
	EXPECT_FALSE(cloud.hasColors());
	EXPECT_FALSE(cloud.hasNormals());
	EXPECT_FALSE(cloud.hasScalars());
}

TEST(ColoredPointCloudTest, AddPositionColorNormalScalar)
{
	ColoredPointCloud cloud;
	cloud.addPosition(Vector3df(1.0f, 2.0f, 3.0f));
	cloud.addColor(Vector3df(1.0f, 0.5f, 0.25f));
	cloud.addNormal(Vector3df(0.0f, 0.0f, 1.0f));
	cloud.addScalar(3.14f);

	ASSERT_EQ(1u, cloud.size());
	EXPECT_TRUE(cloud.hasColors());
	EXPECT_TRUE(cloud.hasNormals());
	EXPECT_TRUE(cloud.hasScalars());
	EXPECT_FLOAT_EQ(3.0f, cloud.getPosition(0).z);
	EXPECT_FLOAT_EQ(0.5f, cloud.getColor(0).y);
	EXPECT_FLOAT_EQ(1.0f, cloud.getNormal(0).z);
	EXPECT_FLOAT_EQ(3.14f, cloud.getScalar(0));
}

TEST(ColoredPointCloudTest, GetPositionsAndSetPositions)
{
	ColoredPointCloud cloud;
	cloud.addPosition(Vector3df(1, 2, 3));
	ASSERT_EQ(1u, cloud.getPositions().size());

	cloud.setPositions({ Vector3df(4, 5, 6), Vector3df(7, 8, 9) });
	ASSERT_EQ(2u, cloud.size());
	EXPECT_FLOAT_EQ(7.0f, cloud.getPositions()[1].x);
	// setPositions() only touches the position array; colors/normals/scalars are untouched.
	EXPECT_FALSE(cloud.hasColors());
}

TEST(ColoredPointCloudTest, WrapsExistingPointCloudColoredData)
{
	PointCloudColoredData data;
	data.positions = { Vector3df(1, 2, 3), Vector3df(4, 5, 6) };
	data.colors = { Vector3df(1, 0, 0), Vector3df(0, 1, 0) };

	ColoredPointCloud cloud(data);

	ASSERT_EQ(2u, cloud.size());
	EXPECT_TRUE(cloud.hasColors());
	EXPECT_FLOAT_EQ(4.0f, cloud.getPosition(1).x);
	EXPECT_FLOAT_EQ(1.0f, cloud.getColor(1).y);
	// The wrapped data is reachable unchanged for APIs that still take
	// PointCloudColoredData directly (e.g. savePointCloud()).
	EXPECT_EQ(2u, cloud.getData().size());
}

TEST(ColoredPointCloudTest, IsUsableAsIPointCloud)
{
	ColoredPointCloud cloud;
	cloud.addPosition(Vector3df(2.0f, 0.0f, 0.0f));

	const IPointCloud& asInterface = cloud;
	EXPECT_EQ(1u, asInterface.size());
	EXPECT_FLOAT_EQ(2.0f, asInterface.getPosition(0).x);
}

// feedPositions() should behave identically to calling add() directly for each point, so
// reuse the same flat-plane setup as NormalEstimatorTest.FlatPlaneNormalsAlignWithZAxis.
TEST(FeedPositionsTest, FeedsPointCloudIntoNormalEstimator)
{
	PointCloud cloud;
	cloud.addPosition(Vector3df(0.0f, 0.0f, 0.0f));
	cloud.addPosition(Vector3df(1.0f, 0.0f, 0.0f));
	cloud.addPosition(Vector3df(-1.0f, 0.0f, 0.0f));
	cloud.addPosition(Vector3df(0.0f, 1.0f, 0.0f));
	cloud.addPosition(Vector3df(0.0f, -1.0f, 0.0f));

	NormalEstimator estimator;
	feedPositions(estimator, cloud);
	estimator.estimate(1.5);

	const auto normals = estimator.getNormals();
	ASSERT_EQ(5u, normals.size());

	const Vector3df zAxis(0.0f, 0.0f, 1.0f);
	for (const auto& n : normals) {
		const auto len = Phantom::Math::getLength(n);
		ASSERT_GT(len, 0.0f);
		const auto cosTheta = std::fabs(glm::dot(glm::normalize(n), zAxis));
		EXPECT_GT(cosTheta, 0.95f);
	}
}

TEST(FeedPositionsTest, FeedsColoredPointCloudPositionsOnly)
{
	ColoredPointCloud cloud;
	cloud.addPosition(Vector3df(1.0f, 0.0f, 0.0f));
	cloud.addPosition(Vector3df(2.0f, 0.0f, 0.0f));
	cloud.addColor(Vector3df(1.0f, 1.0f, 1.0f)); // colors not consumed by feedPositions()

	RecordingConsumer consumer;
	feedPositions(consumer, cloud);

	ASSERT_EQ(2u, consumer.received.size());
	EXPECT_FLOAT_EQ(1.0f, consumer.received[0].x);
	EXPECT_FLOAT_EQ(2.0f, consumer.received[1].x);
}

TEST(PointAttributesTest, ViewsBorrowStorageAndPositionInputNeedsNoAttributes)
{
	PointAttributes data;
	EXPECT_TRUE(data.validate().empty());
	data.positions = { { 1, 2, 3 }, { -4, 5, 6 } };
	const auto view = data.view();
	static_assert(std::is_same_v<decltype(view.positions)::element_type, const Vector3df>);
	EXPECT_EQ(data.positions.data(), view.positions.data());
	EXPECT_TRUE(view.colors.empty());
	EXPECT_TRUE(view.radii.empty());
	EXPECT_TRUE(view.validate().empty());
	RecordingConsumer consumer;
	feedPositions(consumer, view.positionsView());
	ASSERT_EQ(2u, consumer.received.size());
	EXPECT_FLOAT_EQ(-4.f, consumer.received[1].x);
	EXPECT_FLOAT_EQ(-4.f, view.positionsView().getBoundingBox().getMin().x);
}

TEST(PointAttributesTest, SharedValidationCoversAllAttributes)
{
	PointAttributes data;
	data.positions = { { 1, 2, 3 }, { 4, 5, 6 } };
	data.colors = { { .2f, .3f, .4f }, { .5f, .6f, .7f } };
	data.normals = { { 0, 1, 0 }, { 0, 0, 1 } };
	data.scalars = { 7, 9 };
	data.radii = { .1f, .2f };
	EXPECT_TRUE(data.validate().empty());
	EXPECT_TRUE(data.view().validate(true).empty());
	const auto good = data;
	for (int attribute = 0; attribute < 4; ++attribute) {
		data = good;
		if (attribute == 0) data.colors.pop_back();
		if (attribute == 1) data.normals.push_back({ 1, 0, 0 });
		if (attribute == 2) data.scalars.pop_back();
		if (attribute == 3) data.radii.pop_back();
		EXPECT_FALSE(data.validate().empty());
	}
	for (int attribute = 0; attribute < 5; ++attribute) {
		data = good;
		const float nan = std::numeric_limits<float>::quiet_NaN();
		if (attribute == 0) data.positions[1].z = nan;
		if (attribute == 1) data.colors[1].y = nan;
		if (attribute == 2) data.normals[1].x = nan;
		if (attribute == 3) data.scalars[1] = nan;
		if (attribute == 4) data.radii[1] = nan;
		EXPECT_FALSE(data.validate().empty());
	}
	for (float radius : { 0.f, -1.f, std::numeric_limits<float>::infinity() }) {
		data = good;
		data.radii[0] = radius;
		EXPECT_FALSE(data.validate().empty());
	}
	data = good;
	data.colors.clear(); data.radii.clear(); data.normals.clear(); data.scalars.clear();
	EXPECT_TRUE(data.validate().empty());
	EXPECT_FALSE(data.view().validate(true).empty());
	data.positions.clear(); data.scalars.push_back(1);
	EXPECT_FALSE(data.validate().empty()); // even an empty cloud cannot have orphan attributes
}

TEST(ColoredPointCloudTest, PositionUpdatesRejectMismatchesWithoutChangingData)
{
	PointCloudColoredData data;
	data.positions = { { 1, 2, 3 } };
	data.colors = { { .2f, .3f, .4f } };
	data.normals = { { 0, 1, 0 } };
	data.scalars = { 7 };
	data.radii = { .1f };
	ColoredPointCloud cloud(data);
	std::string error;
	EXPECT_FALSE(cloud.tryAddPosition({ 4, 5, 6 }, &error));
	EXPECT_FALSE(error.empty());
	EXPECT_FALSE(cloud.trySetPositions({}, &error));
	EXPECT_FALSE(cloud.trySetPositions({ { std::numeric_limits<float>::infinity(), 0, 0 } }, &error));
	IPointCloud& legacy = cloud;
	legacy.addPosition({ 4, 5, 6 });
	legacy.setPositions({});
	ASSERT_EQ(1u, cloud.size());
	EXPECT_FLOAT_EQ(1, cloud.getPosition(0).x);
	EXPECT_FLOAT_EQ(.2f, cloud.getColor(0).x);
	EXPECT_FLOAT_EQ(1, cloud.getNormal(0).y);
	EXPECT_FLOAT_EQ(7, cloud.getScalar(0));
	EXPECT_FLOAT_EQ(.1f, cloud.getData().radii[0]);
	EXPECT_TRUE(cloud.trySetPositions({ { 4, 5, 6 } }, &error));
	EXPECT_TRUE(error.empty());
	EXPECT_FLOAT_EQ(4, cloud.getPosition(0).x);
	EXPECT_FLOAT_EQ(.2f, cloud.getColor(0).x);
}

TEST(PointAttributesTest, PositionOnlyUpdatesAndFailurePreserveStorage)
{
	PointAttributes data;
	EXPECT_TRUE(data.tryAddPosition({ 1, 2, 3 }));
	const auto* storage = data.positions.data();
	EXPECT_FALSE(data.tryAddPosition({ 0, std::numeric_limits<float>::quiet_NaN(), 0 }));
	EXPECT_EQ(storage, data.positions.data());
	EXPECT_TRUE(data.trySetPositions({ { 4, 5, 6 }, { 7, 8, 9 } }));
	EXPECT_EQ(2u, data.size());
	EXPECT_TRUE(data.colors.empty());
	EXPECT_TRUE(data.radii.empty());
}
