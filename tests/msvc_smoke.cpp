// A0 算術コアのスモーク検査（NEXT_PLANS_REVIEW §6.3 で承認された新規ファイル）。
//
// 目的: MSVC / GCC / Clang でコアが「コンパイルでき、既知の答えを返す」ことだけを確認する。
// 制約（承認条件）:
//   - GMP に依存しない。POSIX に依存しない（<cstdio> のみ）。本番コアとは別ターゲット。
//   - 検査対象は SPEC 版0.5 に定めた既知値に限る。
// ★ このスモークの成功を、A0 の GMP 差分試験（EA-01〜EA-12）全体の成功に読み替えない。
//    差分試験は GMP と POSIX を使うため Windows では未実行のままである。
#include <cstdio>

#include "ember/geometry.hpp"

namespace {

int g_failures = 0;

void check(bool cond, const char* what) {
  if (!cond) {
    ++g_failures;
    std::printf("SMOKE FAIL: %s\n", what);
  }
}

// BoundedInt を小さな符号付き整数と比較する（スモーク用。値が int64 に収まる前提）
template <int B>
bool equals_small(const ember::BoundedInt<B>& v, long long expected) {
  // 下位肢と符号拡張だけで判定する（GMP を使わない）
  const bool neg = v.raw_limb(ember::BoundedInt<B>::limb_count - 1) >> 63;
  const unsigned long long lo = v.raw_limb(0);
  if (neg != (expected < 0)) return false;
  if (lo != static_cast<unsigned long long>(expected)) return false;
  // 上位肢が符号拡張どおりか
  const unsigned long long ext = neg ? ~0ULL : 0ULL;
  for (int i = 1; i < ember::BoundedInt<B>::limb_count; ++i)
    if (v.raw_limb(i) != ext) return false;
  return true;
}

}  // namespace

int main() {
  using namespace ember;

  // --- 1. 検査つき入口（H-7a / H-7b） ---------------------------------------
  check(Entry::make_point(0, 0, 0).ok(), "原点の点を作れる");
  check(Entry::make_point(kCoordLimitV, -kCoordLimitV, kCoordLimitV).ok(), "境界 ±V を受理する");
  check(!Entry::make_point(kCoordLimitV + 1, 0, 0).ok(), "V+1 を拒否する");
  {
    auto r = Entry::make_point(kCoordLimitV + 1, 0, 0);
    check(r.has_error(PointEntryError::out_of_range), "V+1 の理由は範囲違反");
  }
  {
    auto r = Entry::make_test_plane(0, 0, 0, 0, 5);  // 範囲内の零法線
    check(!r.ok() && r.has_error(PlaneEntryError::degenerate_plane),
          "範囲内の零法線は無効な平面（範囲違反ではない）");
  }

  // --- 2. OP-1: 三点から平面（向きと係数） ----------------------------------
  {
    auto p = Entry::make_point(0, 0, 0).value();
    auto q = Entry::make_point(1, 0, 0).value();
    auto r = Entry::make_point(0, 1, 0).value();
    auto pl = plane_from_points(p, q, r);
    check(pl.ok(), "非退化の三点から平面を作れる");
    if (pl.ok()) {
      // (1,0,0)x(0,1,0) = (0,0,1)、d = -(n・p) = 0
      check(equals_small(pl.value().a(), 0) && equals_small(pl.value().b(), 0) &&
                equals_small(pl.value().c(), 1) && equals_small(pl.value().d(), 0),
            "法線 (0,0,1)、定数項 0");
    }
    // 頂点の順序を入れ替えると法線が反転する
    auto pl2 = plane_from_points(p, r, q);
    check(pl2.ok() && equals_small(pl2.value().c(), -1), "順序を入れ替えると法線が反転する");
    // 共線・重複は失敗
    auto c2 = Entry::make_point(2, 0, 0).value();
    auto bad = plane_from_points(p, q, c2);
    check(!bad.ok() && bad.has_error(PlaneFromPointsError::degenerate_points), "共線三点は失敗");
    check(!plane_from_points(p, p, q).ok(), "重複点は失敗");
  }

  // --- 3. OP-4: 三平面の交点（SPEC §3.1 の確認例） --------------------------
  auto s1 = Entry::make_test_plane(1, 0, 0, -1, static_cast<unsigned long long>(-1));
  auto s2 = Entry::make_test_plane(0, 1, 0, -1, static_cast<unsigned long long>(-2));
  auto s3 = Entry::make_test_plane(0, 0, 1, -1, static_cast<unsigned long long>(-3));
  check(s1.ok() && s2.ok() && s3.ok(), "確認例の 3 平面を作れる");
  if (s1.ok() && s2.ok() && s3.ok()) {
    auto h = intersect_3_planes(s1.value(), s2.value(), s3.value());
    check(h.ok(), "確認例の交点が存在する");
    if (h.ok()) {
      check(equals_small(h.value().x1(), 1) && equals_small(h.value().x2(), 2) &&
                equals_small(h.value().x3(), 3) && equals_small(h.value().x4(), 1),
            "確認例の交点は (1,2,3,1)");
    }
    // 先頭 2 枚を交換すると (-1,-2,-3,-1)
    auto h2 = intersect_3_planes(s2.value(), s1.value(), s3.value());
    check(h2.ok(), "交換後も交点が存在する");
    if (h2.ok()) {
      check(equals_small(h2.value().x1(), -1) && equals_small(h2.value().x2(), -2) &&
                equals_small(h2.value().x3(), -3) && equals_small(h2.value().x4(), -1),
            "交換後の交点は (-1,-2,-3,-1)");
    }
    // 平行な 2 枚を含めると一意な交点なし
    auto par = Entry::make_test_plane(1, 0, 0, -1, static_cast<unsigned long long>(-5));
    check(par.ok(), "平行平面を作れる");
    if (par.ok()) {
      auto ng = intersect_3_planes(s1.value(), par.value(), s2.value());
      check(!ng.ok() && ng.has_error(IntersectError::no_unique_intersection),
            "平行を含む 3 枚は一意な交点なし");
    }

    // --- 4. OP-5: 分類（正・負・厳密 0、および同次分母の符号） ---------------
    if (h.ok() && h2.ok()) {
      auto on = Entry::make_test_plane(1, 1, 1, -1, static_cast<unsigned long long>(-6));
      auto up = Entry::make_test_plane(1, 1, 1, -1, static_cast<unsigned long long>(-7));
      auto dn = Entry::make_test_plane(1, 1, 1, -1, static_cast<unsigned long long>(-5));
      check(on.ok() && up.ok() && dn.ok(), "判定用の平面を作れる");
      if (on.ok() && up.ok() && dn.ok()) {
        check(classify(h.value(), on.value()) == 0, "交点は x+y+z-6=0 上（厳密 0）");
        check(classify(h.value(), up.value()) == -1, "x+y+z-7 に対して負側");
        check(classify(h.value(), dn.value()) == +1, "x+y+z-5 に対して正側");
        // 同次分母が負の表現でも分類は同じ（sign(x4) を含む契約）
        check(classify(h2.value(), on.value()) == 0, "負の分母でも厳密 0");
        check(classify(h2.value(), up.value()) == -1, "負の分母でも負側");
        check(classify(h2.value(), dn.value()) == +1, "負の分母でも正側");
      }
    }
  }

  // --- 5. OP-2 / OP-3 -------------------------------------------------------
  {
    auto a = Entry::make_test_plane(1, 2, 3, 0, 7);
    auto b = Entry::make_test_plane(2, 4, 6, 0, 11);  // 平行（スケール違い）
    auto c = Entry::make_test_plane(1, 2, 4, 0, 7);   // 非平行
    check(a.ok() && b.ok() && c.ok(), "平行性検査の平面を作れる");
    if (a.ok() && b.ok() && c.ok()) {
      check(are_planes_parallel(a.value(), b.value()), "スケール違いは平行");
      check(!are_planes_parallel(a.value(), c.value()), "非平行を平行と言わない");
    }
    // OP-3: 平面上の整数点は厳密 0
    auto pl = Entry::make_test_plane(1, 1, 1, -1, static_cast<unsigned long long>(-6));
    auto pt = Entry::make_point(1, 2, 3).value();
    auto out = Entry::make_point(1, 2, 4).value();
    if (pl.ok()) {
      check(evaluate_at_integer_point(pl.value(), pt).sign() == 0, "平面上の整数点は厳密 0");
      check(evaluate_at_integer_point(pl.value(), out).sign() == +1, "平面の外は非零");
    }
  }

  if (g_failures == 0) {
    std::printf("msvc_smoke: OK（A0 コアの既知値をすべて再現）\n");
    std::printf("注記: これはコンパイルと既知値の確認であり、GMP 差分試験の代替ではない。\n");
    return 0;
  }
  std::printf("msvc_smoke: 失敗 %d 件\n", g_failures);
  return 1;
}
