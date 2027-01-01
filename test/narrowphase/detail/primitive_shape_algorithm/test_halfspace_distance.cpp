// Regression tests for distance queries involving Halfspace.

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

#include "fcl/geometry/bvh/BVH_model.h"
#include "fcl/geometry/shape/box.h"
#include "fcl/geometry/shape/capsule.h"
#include "fcl/geometry/shape/cone.h"
#include "fcl/geometry/shape/convex.h"
#include "fcl/geometry/shape/cylinder.h"
#include "fcl/geometry/shape/ellipsoid.h"
#include "fcl/geometry/shape/halfspace.h"
#include "fcl/geometry/shape/plane.h"
#include "fcl/geometry/shape/sphere.h"
#include "fcl/math/bv/OBBRSS.h"
#include "fcl/narrowphase/collision_object.h"
#include "fcl/narrowphase/distance.h"

namespace fcl {
namespace {

template <typename S>
void ExpectVectorNear(const Vector3<S>& actual, const Vector3<S>& expected,
                      S tolerance) {
  EXPECT_NEAR(actual[0], expected[0], tolerance);
  EXPECT_NEAR(actual[1], expected[1], tolerance);
  EXPECT_NEAR(actual[2], expected[2], tolerance);
}

template <typename S>
void CheckSignedHalfspaceDistance(
    const std::shared_ptr<CollisionGeometry<S>>& shape,
    const Transform3<S>& X_WS, const std::shared_ptr<Halfspace<S>>& halfspace,
    const Transform3<S>& X_WH, S expected_distance,
    const Vector3<S>& expected_shape_point,
    const Vector3<S>& expected_halfspace_point, S tolerance) {
  CollisionObject<S> shape_object(shape, X_WS);
  CollisionObject<S> halfspace_object(halfspace, X_WH);
  for (GJKSolverType solver_type : {GST_LIBCCD, GST_INDEP}) {
    DistanceRequest<S> request;
    request.enable_signed_distance = true;
    request.enable_nearest_points = true;
    request.gjk_solver_type = solver_type;

    DistanceResult<S> result;
    const S returned =
        distance(&shape_object, &halfspace_object, request, result);
    EXPECT_NEAR(result.min_distance, expected_distance, tolerance);
    EXPECT_NEAR(returned, expected_distance, tolerance);
    ExpectVectorNear(result.nearest_points[0], expected_shape_point, tolerance);
    ExpectVectorNear(result.nearest_points[1], expected_halfspace_point,
                     tolerance);

    DistanceResult<S> reverse_result;
    const S reverse_returned =
        distance(&halfspace_object, &shape_object, request, reverse_result);
    EXPECT_NEAR(reverse_result.min_distance, expected_distance, tolerance);
    EXPECT_NEAR(reverse_returned, expected_distance, tolerance);
    ExpectVectorNear(reverse_result.nearest_points[0], expected_halfspace_point,
                     tolerance);
    ExpectVectorNear(reverse_result.nearest_points[1], expected_shape_point,
                     tolerance);
  }
}

template <typename S>
void TestBoxHalfspaceIssue623(S tolerance) {
  auto box = std::make_shared<Box<S>>(4, 4, 4);
  auto halfspace = std::make_shared<Halfspace<S>>(Vector3<S>(1, 0, 0), 0);
  CollisionObject<S> box_object(box, Transform3<S>::Identity());
  CollisionObject<S> halfspace_object(halfspace, Transform3<S>::Identity());

  DistanceRequest<S> request;
  DistanceResult<S> result;
  const S returned = distance(&box_object, &halfspace_object, request, result);
  EXPECT_TRUE(std::isfinite(returned));
  EXPECT_TRUE(std::isfinite(result.min_distance));
  EXPECT_LE(returned, S(0));
  EXPECT_LE(result.min_distance, S(0));

  request.enable_signed_distance = true;
  request.enable_nearest_points = true;
  DistanceResult<S> signed_result;
  const S signed_returned =
      distance(&box_object, &halfspace_object, request, signed_result);
  EXPECT_NEAR(signed_result.min_distance, S(-2), tolerance);
  EXPECT_NEAR(signed_returned, S(-2), tolerance);
  ExpectVectorNear(signed_result.nearest_points[0], Vector3<S>(-2, 0, 0),
                   tolerance);
  ExpectVectorNear(signed_result.nearest_points[1], Vector3<S>(0, 0, 0),
                   tolerance);
}

Transform3<double> TranslateX(double x) {
  Transform3<double> tf = Transform3<double>::Identity();
  tf.translation() = Vector3<double>(x, 0, 0);
  return tf;
}

Transform3<double> RotateZ90() {
  Transform3<double> tf = Transform3<double>::Identity();
  tf.linear() << 0, -1, 0, 1, 0, 0, 0, 0, 1;
  return tf;
}

Transform3<double> RotateY90() {
  Transform3<double> tf = Transform3<double>::Identity();
  tf.linear() << 0, 0, 1, 0, 1, 0, -1, 0, 0;
  return tf;
}

TEST(HalfspaceDistance, BoxHalfspaceIssue623Float) {
  TestBoxHalfspaceIssue623<float>(1e-5f);
}

TEST(HalfspaceDistance, BoxHalfspaceIssue623Double) {
  TestBoxHalfspaceIssue623<double>(1e-9);
}

TEST(HalfspaceDistance, BoxSeparatedAndRotated) {
  const double tolerance = 1e-9;
  auto halfspace =
      std::make_shared<Halfspace<double>>(Vector3<double>(1, 0, 0), 0);
  CheckSignedHalfspaceDistance<double>(
      std::make_shared<Box<double>>(4, 4, 4), TranslateX(4), halfspace,
      Transform3<double>::Identity(), 2, Vector3<double>(2, 0, 0),
      Vector3<double>(0, 0, 0), tolerance);

  auto rotated_halfspace =
      std::make_shared<Halfspace<double>>(Vector3<double>(1, 0, 0), -5);
  CheckSignedHalfspaceDistance<double>(
      std::make_shared<Box<double>>(2, 4, 6), RotateZ90(), rotated_halfspace,
      Transform3<double>::Identity(), 3, Vector3<double>(-2, 0, 0),
      Vector3<double>(-5, 0, 0), tolerance);
}

TEST(HalfspaceDistance, BasicShapes) {
  const double tolerance = 1e-9;
  const Transform3<double> identity = Transform3<double>::Identity();
  auto halfspace =
      std::make_shared<Halfspace<double>>(Vector3<double>(1, 0, 0), 0);

  CheckSignedHalfspaceDistance<double>(
      std::make_shared<Sphere<double>>(1), TranslateX(4), halfspace, identity,
      3, Vector3<double>(3, 0, 0), Vector3<double>(0, 0, 0), tolerance);
  CheckSignedHalfspaceDistance<double>(
      std::make_shared<Sphere<double>>(1), TranslateX(0.5), halfspace, identity,
      -0.5, Vector3<double>(-0.5, 0, 0), Vector3<double>(0, 0, 0), tolerance);

  CheckSignedHalfspaceDistance<double>(
      std::make_shared<Ellipsoid<double>>(1, 2, 3), TranslateX(5), halfspace,
      identity, 4, Vector3<double>(4, 0, 0), Vector3<double>(0, 0, 0),
      tolerance);
  CheckSignedHalfspaceDistance<double>(
      std::make_shared<Ellipsoid<double>>(1, 2, 3), TranslateX(5) * RotateZ90(),
      halfspace, identity, 3, Vector3<double>(3, 0, 0),
      Vector3<double>(0, 0, 0), tolerance);

  CheckSignedHalfspaceDistance<double>(std::make_shared<Capsule<double>>(1, 4),
                                       TranslateX(4), halfspace, identity, 3,
                                       Vector3<double>(3, 0, 0),
                                       Vector3<double>(0, 0, 0), tolerance);
  CheckSignedHalfspaceDistance<double>(std::make_shared<Capsule<double>>(1, 4),
                                       TranslateX(4) * RotateY90(), halfspace,
                                       identity, 1, Vector3<double>(1, 0, 0),
                                       Vector3<double>(0, 0, 0), tolerance);
  CheckSignedHalfspaceDistance<double>(
      std::make_shared<Capsule<double>>(1, 4), identity, halfspace, identity,
      -1, Vector3<double>(-1, 0, 0), Vector3<double>(0, 0, 0), tolerance);

  CheckSignedHalfspaceDistance<double>(std::make_shared<Cylinder<double>>(1, 4),
                                       TranslateX(4), halfspace, identity, 3,
                                       Vector3<double>(3, 0, 0),
                                       Vector3<double>(0, 0, 0), tolerance);
  CheckSignedHalfspaceDistance<double>(std::make_shared<Cylinder<double>>(1, 4),
                                       TranslateX(4) * RotateY90(), halfspace,
                                       identity, 2, Vector3<double>(2, 0, 0),
                                       Vector3<double>(0, 0, 0), tolerance);

  CheckSignedHalfspaceDistance<double>(
      std::make_shared<Cone<double>>(1, 4), TranslateX(4), halfspace, identity,
      3, Vector3<double>(3, 0, -2), Vector3<double>(0, 0, -2), tolerance);

  auto vertices = std::make_shared<std::vector<Vector3<double>>>();
  vertices->emplace_back(0, 0, 0);
  vertices->emplace_back(1, 0, 0);
  vertices->emplace_back(0, 1, 0);
  vertices->emplace_back(0, 0, 1);
  auto faces = std::make_shared<std::vector<int>>();
  auto add_triangle = [&faces](int v0, int v1, int v2) {
    faces->push_back(3);
    faces->push_back(v0);
    faces->push_back(v1);
    faces->push_back(v2);
  };
  add_triangle(0, 2, 1);
  add_triangle(0, 1, 3);
  add_triangle(0, 3, 2);
  add_triangle(2, 3, 1);
  auto convex = std::make_shared<Convex<double>>(vertices, 4, faces);
  auto shifted_halfspace =
      std::make_shared<Halfspace<double>>(Vector3<double>(1, 0, 0), -1);
  CheckSignedHalfspaceDistance<double>(convex, identity, shifted_halfspace,
                                       identity, 1, Vector3<double>(0, 0, 0),
                                       Vector3<double>(-1, 0, 0), tolerance);
  auto crossing_halfspace =
      std::make_shared<Halfspace<double>>(Vector3<double>(1, 0, 0), 0.5);
  CheckSignedHalfspaceDistance<double>(convex, identity, crossing_halfspace,
                                       identity, -0.5, Vector3<double>(0, 0, 0),
                                       Vector3<double>(0.5, 0, 0), tolerance);
}

TEST(HalfspaceDistance, PlaneAndHalfspace) {
  const double tolerance = 1e-9;
  const Transform3<double> identity = Transform3<double>::Identity();
  auto halfspace =
      std::make_shared<Halfspace<double>>(Vector3<double>(1, 0, 0), 0);
  auto plane_outside =
      std::make_shared<Plane<double>>(Vector3<double>(1, 0, 0), 4);
  auto plane_inside =
      std::make_shared<Plane<double>>(Vector3<double>(1, 0, 0), -4);
  auto plane_opposite =
      std::make_shared<Plane<double>>(Vector3<double>(-1, 0, 0), -4);
  CheckSignedHalfspaceDistance<double>(plane_outside, identity, halfspace,
                                       identity, 4, Vector3<double>(4, 0, 0),
                                       Vector3<double>(0, 0, 0), tolerance);
  CheckSignedHalfspaceDistance<double>(plane_inside, identity, halfspace,
                                       identity, -4, Vector3<double>(-4, 0, 0),
                                       Vector3<double>(0, 0, 0), tolerance);
  CheckSignedHalfspaceDistance<double>(plane_opposite, identity, halfspace,
                                       identity, 4, Vector3<double>(4, 0, 0),
                                       Vector3<double>(0, 0, 0), tolerance);

  auto halfspace_far =
      std::make_shared<Halfspace<double>>(Vector3<double>(-1, 0, 0), -5);
  CheckSignedHalfspaceDistance<double>(halfspace, identity, halfspace_far,
                                       identity, 5, Vector3<double>(0, 0, 0),
                                       Vector3<double>(5, 0, 0), tolerance);

  auto halfspace_left =
      std::make_shared<Halfspace<double>>(Vector3<double>(1, 0, 0), 1);
  auto halfspace_right =
      std::make_shared<Halfspace<double>>(Vector3<double>(-1, 0, 0), 1);
  CheckSignedHalfspaceDistance<double>(
      halfspace_left, identity, halfspace_right, identity, -2,
      Vector3<double>(1, 0, 0), Vector3<double>(-1, 0, 0), tolerance);

  DistanceRequest<double> request;
  DistanceResult<double> result;
  CollisionObject<double> right_object(halfspace_right);
  CollisionObject<double> left_object(halfspace_left);
  EXPECT_NEAR(distance(&right_object, &left_object, request, result), -1,
              tolerance);
}

TEST(HalfspaceDistance, MeshHalfspace) {
  const double tolerance = 1e-9;
  auto mesh = std::make_shared<BVHModel<OBBRSS<double>>>();
  mesh->beginModel();
  mesh->addTriangle(Vector3<double>(3, -1, -1), Vector3<double>(3, 1, -1),
                    Vector3<double>(3, 0, 1));
  mesh->endModel();
  auto halfspace =
      std::make_shared<Halfspace<double>>(Vector3<double>(1, 0, 0), 0);

  CollisionObject<double> mesh_object(mesh, Transform3<double>::Identity());
  CollisionObject<double> halfspace_object(halfspace,
                                           Transform3<double>::Identity());
  DistanceRequest<double> request;
  request.enable_signed_distance = true;
  request.enable_nearest_points = true;
  for (GJKSolverType solver_type : {GST_LIBCCD, GST_INDEP}) {
    request.gjk_solver_type = solver_type;
    DistanceResult<double> result;
    const double returned =
        distance(&mesh_object, &halfspace_object, request, result);
    EXPECT_NEAR(result.min_distance, 3, tolerance);
    EXPECT_NEAR(returned, 3, tolerance);
    EXPECT_NEAR(result.nearest_points[0][0], 3, tolerance);
    EXPECT_NEAR(result.nearest_points[1][0], 0, tolerance);

    DistanceResult<double> reverse_result;
    const double reverse_returned =
        distance(&halfspace_object, &mesh_object, request, reverse_result);
    EXPECT_NEAR(reverse_result.min_distance, 3, tolerance);
    EXPECT_NEAR(reverse_returned, 3, tolerance);
  }

  auto inside_mesh = std::make_shared<BVHModel<OBBRSS<double>>>();
  inside_mesh->beginModel();
  inside_mesh->addTriangle(Vector3<double>(-1, -1, -1),
                           Vector3<double>(-1, 1, -1),
                           Vector3<double>(-1, 0, 1));
  inside_mesh->endModel();
  CollisionObject<double> inside_object(inside_mesh,
                                        Transform3<double>::Identity());
  request.gjk_solver_type = GST_LIBCCD;
  DistanceResult<double> collision_result;
  const double collision_returned =
      distance(&inside_object, &halfspace_object, request, collision_result);
  EXPECT_NEAR(collision_result.min_distance, -1, tolerance);
  EXPECT_NEAR(collision_returned, -1, tolerance);
}

}  // namespace
}  // namespace fcl

int main(int argc, char* argv[]) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
