/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026. Jelle Feringa
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

// Tests the sign of the penetration depth reported by sphereTriangleIntersect,
// directly and through fcl::collide against a mesh, with a sphere-box contact
// on the same plane as reference.

#include "fcl/narrowphase/detail/primitive_shape_algorithm/sphere_triangle-inl.h"

#include <memory>

#include <gtest/gtest.h>

#include "fcl/geometry/bvh/BVH_model.h"
#include "fcl/geometry/shape/box.h"
#include "fcl/geometry/shape/sphere.h"
#include "fcl/math/bv/OBBRSS.h"
#include "fcl/narrowphase/collision.h"
#include "fcl/narrowphase/collision_object.h"

namespace fcl {
namespace detail {
namespace {

// A sphere of radius 0.5 centred 0.4 above the plane z = 0 penetrates it by
// 0.1.
constexpr double kRadius = 0.5;
constexpr double kHeight = 0.4;
constexpr double kDepth = kRadius - kHeight;

template <typename S>
S Tolerance() {
  return 10 * constants<S>::eps();
}

// The plane z = 0 as one triangle large enough to contain the contact.
template <typename S>
void PlaneTriangle(Vector3<S>* p1, Vector3<S>* p2, Vector3<S>* p3) {
  *p1 = Vector3<S>(-10, -10, 0);
  *p2 = Vector3<S>(10, -10, 0);
  *p3 = Vector3<S>(0, 10, 0);
}

// The sphere's centre projects inside the triangle, above its plane.
template <typename S>
void FaceContact() {
  const Sphere<S> sphere{S(kRadius)};
  const Transform3<S> X_WS(Translation3<S>(S(0), S(0), S(kHeight)));
  Vector3<S> p1, p2, p3;
  PlaneTriangle(&p1, &p2, &p3);
  Vector3<S> p_WC;
  S depth;
  Vector3<S> normal;
  ASSERT_TRUE(sphereTriangleIntersect(sphere, X_WS, p1, p2, p3, &p_WC, &depth,
                                      &normal));
  EXPECT_NEAR(depth, S(kDepth), Tolerance<S>());
  EXPECT_NEAR(normal(2), S(-1), Tolerance<S>());
}

// The sphere's centre lies in the triangle's plane: the depth is the radius.
template <typename S>
void CentreOnPlane() {
  const Sphere<S> sphere{S(kRadius)};
  const Transform3<S> X_WS = Transform3<S>::Identity();
  Vector3<S> p1, p2, p3;
  PlaneTriangle(&p1, &p2, &p3);
  Vector3<S> p_WC;
  S depth;
  Vector3<S> normal;
  ASSERT_TRUE(sphereTriangleIntersect(sphere, X_WS, p1, p2, p3, &p_WC, &depth,
                                      &normal));
  EXPECT_NEAR(depth, S(kRadius), Tolerance<S>());
}

GTEST_TEST(SphereTrianglePrimitiveTest, PenetrationDepthIsPositive) {
  FaceContact<float>();
  FaceContact<double>();
  CentreOnPlane<float>();
  CentreOnPlane<double>();
}

// fcl::collide reports the same depth for a sphere penetrating a mesh as for
// the same sphere penetrating a box with a face on the same plane, in either
// argument order.
GTEST_TEST(SphereTrianglePrimitiveTest, MeshDepthMatchesBoxDepth) {
  using S = double;
  CollisionObject<S> sphere(
      std::make_shared<Sphere<S>>(kRadius),
      Transform3<S>(Translation3<S>(S(0), S(0), S(kHeight))));

  Vector3<S> p1, p2, p3;
  PlaneTriangle(&p1, &p2, &p3);
  auto triangle = std::make_shared<BVHModel<OBBRSS<S>>>();
  triangle->beginModel();
  triangle->addTriangle(p1, p2, p3);
  triangle->endModel();
  CollisionObject<S> mesh(triangle, Transform3<S>::Identity());

  // A box whose top face is the plane z = 0.
  CollisionObject<S> box(std::make_shared<Box<S>>(S(20), S(20), S(1)),
                         Transform3<S>(Translation3<S>(S(0), S(0), S(-0.5))));

  for (CollisionObject<S>* other : {&mesh, &box}) {
    for (const bool sphere_first : {true, false}) {
      CollisionRequest<S> request(1, true);
      CollisionResult<S> result;
      if (sphere_first)
        collide(&sphere, other, request, result);
      else
        collide(other, &sphere, request, result);
      ASSERT_EQ(result.numContacts(), 1u);
      EXPECT_NEAR(result.getContact(0).penetration_depth, S(kDepth),
                  Tolerance<S>())
          << (other == &mesh ? "mesh" : "box")
          << (sphere_first ? ", sphere first" : ", sphere second");
    }
  }
}

} // namespace
} // namespace detail
} // namespace fcl

//==============================================================================
int main(int argc, char *argv[]) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
