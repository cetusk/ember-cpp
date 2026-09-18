#ifndef EMBER_TOOL_CORE_TYPES_HPP
#define EMBER_TOOL_CORE_TYPES_HPP

// ---- コアの型を ember_tool から使えるようにする --------------------------------
//
// ★ src/ember/*.hpp の型は【全部 namespace ember の中】にある。
//   ember_tool は ember の入れ子ではないので、修飾なしでは見えない。
// ★ using namespace ember;（using ディレクティブ）は使わない。
//   ember::detail（bounded_int.hpp）と ember_tool::detail が同名で、
//   detail:: の未修飾参照が取込み順で曖昧になり得るため。
//   → 必要な名前だけを using 宣言で取り込む。

#include "ember/boolean.hpp"
#include "ember/bounded_int.hpp"
#include "ember/bsp.hpp"
#include "ember/fallible.hpp"
#include "ember/generate.hpp"
#include "ember/geometry.hpp"
#include "ember/polygon.hpp"
#include "ember/trace.hpp"

namespace ember_tool {

// 算術の器
using ember::BoundedInt;
using ember::Fallible;
// 幾何
using ember::Entry;
using ember::EdgePlane;
using ember::HomogeneousPoint;
using ember::PlaneEntryError;
using ember::PlaneFromPointsError;
using ember::QuantizedPoint;
using ember::SupportPlane;
using ember::TrianglePlanes;
using ember::kCoordLimitV;
using ember::triangle_planes_from_points;
// 多角形
using ember::BoundKind;
using ember::PolygonBounds;
using ember::VertexEnumError;
using ember::VertexSlot;
using ember::enumerate_vertices;
// BSP
using ember::BspError;
using ember::BspNode;
using ember::CutPlaneRef;
// 追跡と生成
using ember::CandidateBudget;
using ember::FpTrapAssurance;
using ember::GenerationError;
using ember::PathSegment;
using ember::SoupFace;

}  // namespace ember_tool

#endif  // EMBER_TOOL_CORE_TYPES_HPP
