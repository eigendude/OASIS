/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/falcon_asset.hpp"

#include <gtest/gtest.h>

using namespace OASIS::TRAIN;

namespace
{
// Reuse a triangle under independent assembly nodes just like the kit
class Assembly : public testing::Test
{
protected:
  aiScene scene;
  aiNode* turret{};
  aiNode* dish{};
  aiNode* mast{};
  aiNode* hull{};

  aiNode* Part(aiNode* parent, const char* name, const aiVector3D& p)
  {
    auto* part = new aiNode(name);
    aiMatrix4x4::Translation(p, part->mTransformation);
    part->mNumMeshes = 1;
    part->mMeshes = new unsigned[1]{0};
    parent->addChildren(1, &part);
    return part;
  }

  void SetUp() override
  {
    scene.mNumMaterials = 1;
    scene.mMaterials = new aiMaterial*[1]{new aiMaterial};
    scene.mNumMeshes = 1;
    scene.mMeshes = new aiMesh*[1]{new aiMesh};
    auto& mesh = *scene.mMeshes[0];
    mesh.mNumVertices = 4;
    // A stray unreferenced point must not become a mount
    mesh.mVertices = new aiVector3D[4]{{0, 0, 0}, {.02f, 0, 0}, {0, .01f, 0}, {0, 12, 0}};
    mesh.mNumFaces = 1;
    mesh.mFaces = new aiFace[1];
    mesh.mFaces[0].mNumIndices = 3;
    mesh.mFaces[0].mIndices = new unsigned[3]{0, 1, 2};
    scene.mRootNode = new aiNode("Ship");
    auto* roof = Part(scene.mRootNode, "Roof", {.03f, .06f, .01f});
    turret = Part(roof, "Pivot | 07.02 Upper quad laser", {-.03f, .04f, -.01f});
    dish = Part(roof, "Radar", {.12f, .06f, .08f});
    mast = Part(turret, "Camera mast", {});
    hull = Part(scene.mRootNode, "Hull", {-.2f, 0, -.1f});
    Part(scene.mRootNode, "Debug axis", {0, 20, 0});
    Part(scene.mRootNode, "Helper", {0, 30, 0});
    Part(scene.mRootNode, "debug rays", {0, 40, 0});
  }
};

TEST_F(Assembly, OnlyVerticalExtremaChangeTheTurretMount)
{
  const auto original = FalconAsset(scene).anchor;
  EXPECT_LT(cv::norm(original - cv::Vec3f(0, .13, 0)), 1e-6);
  dish->mTransformation.b4 += .04f;
  EXPECT_LT(cv::norm(FalconAsset(scene).anchor - cv::Vec3f(0, .17, 0)), 1e-6);
  mast->mTransformation.b4 += .16f;
  EXPECT_LT(cv::norm(FalconAsset(scene).anchor - cv::Vec3f(0, .17, 0)), 1e-6);
  hull->mTransformation.a4 = -.85f;
  hull->mTransformation.c4 = .55f;
  EXPECT_LT(cv::norm(FalconAsset(scene).anchor - cv::Vec3f(0, .17, 0)), 1e-6);
}

TEST_F(Assembly, HardwareAndHelperSubtreesNeverRaiseTheLens)
{
  for (const auto* name : {"FalconCameraRig", "Mast", "FOV", "View polygon", "Custom mount"})
  {
    auto* part = Part(turret, name, {.01f, .8f, .02f});
    Part(part, "Bracket", {0, 1, 0});
    if (part->mName == aiString("Custom mount"))
    {
      part->mMetaData = aiMetadata::Alloc(1);
      part->mMetaData->Set(0, "excludeFromHull", true);
    }
  }
  EXPECT_LT(cv::norm(FalconAsset(scene).anchor - cv::Vec3f(0, .13, 0)), 1e-6);
}

TEST_F(Assembly, ChecksBothTurntablePartsAndRequiresAnAxis)
{
  turret->mName.Set("Unlabelled assembly");
  EXPECT_THROW(FalconAsset{scene}, std::runtime_error);
  auto* top = Part(turret, "Turntable top", {.009f, 0, -.004f});
  top->mMetaData = aiMetadata::Alloc(2);
  top->mMetaData->Set(0, "reference", uint64_t{849});
  top->mMetaData->Set(1, "ldraw", aiString("3679.dat"));
  auto* base = Part(turret, "0850  3680  |  Turntable base", {.009f, -.003f, -.004f});
  EXPECT_LT(cv::norm(FalconAsset(scene).anchor - cv::Vec3f(.009, .13, -.004)), 1e-6);
  base->mTransformation.a4 += .001f;
  EXPECT_THROW(FalconAsset{scene}, std::runtime_error);
  base->mName.Set("Modified base");
  top->mName.Set("FalconTopTurret");
  EXPECT_LT(cv::norm(FalconAsset(scene).anchor - cv::Vec3f(.009, .13, -.004)), 1e-6);
}

TEST_F(Assembly, AppliesParentRotationAndScaleBeforeFindingTheTop)
{
  // Rotate the root's scaled +X into world +Y
  aiMatrix4x4 scale;
  aiMatrix4x4::Scaling({2, 1, 1}, scale);
  auto& transform = scene.mRootNode->mTransformation;
  aiMatrix4x4::RotationZ(CV_PI / 2, transform);
  transform *= scale;
  transform.a4 = .2f;
  transform.c4 = -.4f;
  // X is .2 minus turret height. Y comes from the outer dish tip
  // at twice the sum of roof, dish and vertex X.
  EXPECT_LT(cv::norm(FalconAsset(scene).anchor - cv::Vec3f(.1, .34, -.4)), 1e-6);
}

TEST_F(Assembly, TiedMaximaAreIndependentOfTraversalAndIndexOrder)
{
  Part(turret, "Second dish", {-.1f, .02f, 0});
  const auto before = FalconAsset(scene).anchor;
  std::swap(scene.mRootNode->mChildren[0], scene.mRootNode->mChildren[1]);
  std::swap(scene.mMeshes[0]->mFaces[0].mIndices[0], scene.mMeshes[0]->mFaces[0].mIndices[2]);
  EXPECT_EQ(before, FalconAsset(scene).anchor);
  EXPECT_LT(cv::norm(before - cv::Vec3f(0, .13, 0)), 1e-6);
}
} // namespace
