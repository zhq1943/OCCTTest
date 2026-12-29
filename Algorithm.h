#pragma once
#include "Tests.h"
#include <gp_Vec3f.hxx>
#include <gp_Vec.hxx>
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
struct TxtBoxInfo
{
	LONG     mID;
	gp_Vec3f mMax;
	gp_Vec3f mMin;

	//通过最大点最小点判断两个box是否相交
	BOOL IfBoxCrossed(const TxtBoxInfo& tmp) {
		// 轴对齐包围盒（AABB）相交判定：三个轴向上的区间均有重叠即相交，边界相接也算相交
		BOOL bOverlapX = (mMin.x() <= tmp.mMax.x() && mMax.x() >= tmp.mMin.x());
		BOOL bOverlapY = (mMin.y() <= tmp.mMax.y() && mMax.y() >= tmp.mMin.y());
		BOOL bOverlapZ = (mMin.z() <= tmp.mMax.z() && mMax.z() >= tmp.mMin.z());
		return (bOverlapX && bOverlapY && bOverlapZ) ? TRUE : FALSE;
	};

	bool operator==(const TxtBoxInfo& tmp) {
		return mID == tmp.mID;
	}

	//Y方向偏移
	void MoveY(const double& dMove) {
		mMax.y() -= dMove;
		mMin.y() -= dMove;
	}

	double High() {
		return mMax.y() - mMin.y();
	}
};
// 侧向柜体在组视图坐标系下的投影矩形（X 为屏幕左右，Y 为屏幕上下，单位同模型）
struct SideCabinetBox2D
{
	size_t cabinetIndex;   // 柜体在 cabinets 中的下标
	double minX;
	double minY;
	double maxX;
	double maxY;
};

class CAlgorithm {
public:
	CAlgorithm() {};
	~CAlgorithm() {};

	static void GroupBoxByLDir(std::vector<JsonWireItem>& vecWriteItems);
	static void MoveBoxNoCrossed(std::vector<TxtBoxInfo>& vecAllBoxes);
	// Cabinets 分组：只按柜体正面（FrontPlnDir + FrontPlnPt）区分方向分组，组号写回
	// CabinetInfo::groupID（0=不参与分组）；台面组合（LT_TaiMianZuHe）与线条 / 脚线
	// （LT_XianTiao）最后用导入阶段提取的轮廓线 / 轨迹与各组总 box 在平面（XY）上判交归属，
	// 可同属多个组；装饰件（LT_ZhuangShiJian 族）按自身包围盒与各组总 box 的相交体积归属。
	// vecShapes 为导入结果几何，新口径不再做实体求距，参数保留以兼容现有调用方。
	static void GroupCabinets(std::vector<CabinetInfo>& vecCabinets,
	                          const std::vector<TopoDS_Shape>& vecShapes);
	// 侧向柜体收集：组内成员的包围盒在组视图坐标系下求"视图左右各外扩 100、高度取并集、
	// 深度取成员实际进深区间并沿 +projDir 朝观察者一侧外扩 100"的区间，
	// 找出方向与本组不平行（既不同向也不反向，即排除平行情况）、投影落在该区间内
	// 且与组内某个成员包围盒的平面间距（XY）不超过 100（邻接约束）的柜体
	// （LT_XianTiao 线条、LT_TaiMianZuHe 台面组合与 LT_ZhuangShiJian 装饰件忽略）。
	// 组总 box 只统计组内柜体，线条 / 台面组合 / 装饰件同样不计入。
	// 判定在组视图坐标系（三轴区间重叠）内完成：视图 Z = projDir（HLR 投影方向，
	// 即组正方向，指向观察者），视图 X = viewUp × projDir（屏幕左右），视图 Y = viewUp（屏幕上下）。
	// outBoxes 回传各侧向柜体在视图坐标下的投影矩形；本组柜体不会被收集。
	static void CollectSideCabinets(const std::vector<CabinetInfo>& vecCabinets,
	                                int groupID,
	                                const gp_Dir& projDir,
	                                const gp_Dir& viewUp,
	                                std::vector<SideCabinetBox2D>& outBoxes);
};

// 把一个柜体的世界包围盒转换到组视图坐标系，求三轴区间（min/max 各 3 个分量）
inline void CabinetBoxInView(const CabinetInfo& info,
                             const gp_Dir& viewX,
                             const gp_Dir& viewUp,
                             const gp_Dir& projDir,
                             double mn[3], double mx[3])
{
	mn[0] = mn[1] = mn[2] = 1.0e300;
	mx[0] = mx[1] = mx[2] = -1.0e300;
	for (int c = 0; c < 8; ++c)
	{
		const gp_Pnt p((c & 1) ? info.boxMax.X() : info.boxMin.X(),
		               (c & 2) ? info.boxMax.Y() : info.boxMin.Y(),
		               (c & 4) ? info.boxMax.Z() : info.boxMin.Z());
		const double v[3] = { p.XYZ().Dot(viewX.XYZ()),
		                      p.XYZ().Dot(viewUp.XYZ()),
		                      p.XYZ().Dot(projDir.XYZ()) };
		for (int k = 0; k < 3; ++k)
		{
			if (v[k] < mn[k]) mn[k] = v[k];
			if (v[k] > mx[k]) mx[k] = v[k];
		}
	}
}

// 立面图相关流程（柜体分组 / 侧向柜体收集 / 立面图导出）中不当作柜体处理的标签：
// 线条（LT_XianTiao，脚线）与台面组合（LT_TaiMianZuHe）规则完全一致——不参与方向分组
// （groupID 恒为 0）、不参与侧向柜体收集；其几何不参与组内 HLR 投影，
// 立面图中按各自包围盒单独绘制矩形轮廓 + 45° 斜线填充（按 lineGroupIDs 归属到组）。
inline bool IsNonCabinetLabel(const std::string& label)
{
	return label.find("LT_XianTiao") != std::string::npos ||
	       label.find("LT_TaiMianZuHe") != std::string::npos;
}

// 装饰件标签（LT_ZhuangShiJian 族：封板 / 装饰板 / 侧夹门等）。装饰件不参与方向分组，
// 柜体分组完成后按自身包围盒与各组总 box 的相交体积归属（见 CAlgorithm::GroupCabinets）。
inline bool IsDecorationLabel(const std::string& label)
{
	return label.find("LT_ZhuangShiJian") != std::string::npos;
}

// 组号 -> 显示编号：1->A、2->B … 26->Z、27->AA（超过 26 组时按字母进位）
inline std::string GroupCode(int groupID)
{
	std::string code;
	int n = groupID;
	while (n > 0)
	{
		const int r = (n - 1) % 26;
		code.insert(code.begin(), static_cast<char>('A' + r));
		n = (n - 1) / 26;
	}
	return code;
}

//vecWriteItems 分组功能。按照JsonBoxItem中DirX的方向分组，同向分为一组，并设置组ID
//组ID从1开始编号；非 Box 条目不含 DirX，不参与分组
inline void CAlgorithm::GroupBoxByLDir(std::vector<JsonWireItem>& vecWriteItems) {

	// 方向比较的角度容差（弧度）：实际数据方向向量含微小数值噪声
	const double angTol = 1.0e-6;
	std::vector<gp_Dir> groupDirs;   // 各分组的方向代表（下标 + 1 即组ID）
	int nextGroupID = 1;

	for (auto& item : vecWriteItems) {
		if (item.kind != JsonWireKind::Box)
			continue;

		JsonBoxItem& box = item.box;
		int groupID = 0;
		for (size_t g = 0; g < groupDirs.size(); ++g) {
			if (box.boxDirX.IsEqual(groupDirs[g], angTol)) {
				groupID = static_cast<int>(g) + 1;
				break;
			}
		}
		// 没有同向的已有分组，则以当前方向新建一组
		if (groupID == 0) {
			groupDirs.push_back(box.boxDirX);
			groupID = nextGroupID++;
		}
		box.groupID = groupID;
	}

}

inline void CAlgorithm::MoveBoxNoCrossed(std::vector<TxtBoxInfo>& vecAllBoxes) {

	const double gap = 10.0;

	// 依次放置每个box，只调整当前box，已放置box保持不动。
	// 当前box每次移动到碰撞box下方并保留间隙；继续下移不会再次与该box相交。
	for (size_t i = 1; i < vecAllBoxes.size(); ++i)
	{
		bool hasCrossed;
		do
		{
			hasCrossed = false;
			for (size_t j = 0; j < i; ++j)
			{
				if (vecAllBoxes[i].IfBoxCrossed(vecAllBoxes[j]) != TRUE)
				{
					continue;
				}

				// MoveY执行减法：移动后 mMax.y() = tmp.mMin.y() - gap。
				const double dMove = static_cast<double>(vecAllBoxes[i].mMax.y())
					- static_cast<double>(vecAllBoxes[j].mMin.y()) + gap;
				vecAllBoxes[i].MoveY(dMove);
				hasCrossed = true;
				break;
			}
		} while (hasCrossed);
	}
}

// 两个轴对齐包围盒在水平面（XY）内的最小间距（相交或相接为 0）。
// 高度方向不参与：同一排里底柜与吊柜高度相差很大，但平面位置相邻，仍应算作同一排。
inline double BoxGapXY(const gp_Pnt& aMin, const gp_Pnt& aMax,
                       const gp_Pnt& bMin, const gp_Pnt& bMax)
{
	// 不用 std::max：工程里 windows.h 的 max 宏会参与替换
	double dx = 0.0, dy = 0.0;
	if (aMin.X() - bMax.X() > dx) dx = aMin.X() - bMax.X();
	if (bMin.X() - aMax.X() > dx) dx = bMin.X() - aMax.X();
	if (aMin.Y() - bMax.Y() > dy) dy = aMin.Y() - bMax.Y();
	if (bMin.Y() - aMax.Y() > dy) dy = bMin.Y() - aMax.Y();
	return std::sqrt(dx * dx + dy * dy);
}

// 两个轴对齐包围盒的相交体积（b 三轴外扩 tol；不相交为 0）。装饰件归属按该体积取最大者。
inline double BoxOverlapVolume(const gp_Pnt& aMin, const gp_Pnt& aMax,
                               const gp_Pnt& bMin, const gp_Pnt& bMax, double tol)
{
	const double aLo[3] = { aMin.X(), aMin.Y(), aMin.Z() };
	const double aHi[3] = { aMax.X(), aMax.Y(), aMax.Z() };
	const double bLo[3] = { bMin.X() - tol, bMin.Y() - tol, bMin.Z() - tol };
	const double bHi[3] = { bMax.X() + tol, bMax.Y() + tol, bMax.Z() + tol };
	double volume = 1.0;
	for (int k = 0; k < 3; ++k)
	{
		const double lo = (aLo[k] > bLo[k]) ? aLo[k] : bLo[k];
		const double hi = (aHi[k] < bHi[k]) ? aHi[k] : bHi[k];
		if (hi <= lo)
			return 0.0;
		volume *= (hi - lo);
	}
	return volume;
}

// 2D 线段与轴对齐矩形（X/Y 各外扩 tol 后）是否相交：线段任一部分落在矩形内即算相交。
// 用参数区间（slab）法求解，两个轴上的可行参数区间有交集即相交。
inline bool SegmentCrossesRectXY(const gp_Pnt2d& a, const gp_Pnt2d& b,
                                 double loX, double hiX, double loY, double hiY)
{
	const double p0[2] = { a.X(), a.Y() };
	const double p1[2] = { b.X(), b.Y() };
	const double lo[2] = { loX, loY };
	const double hi[2] = { hiX, hiY };
	double t0 = 0.0, t1 = 1.0;
	for (int k = 0; k < 2; ++k)
	{
		const double d = p1[k] - p0[k];
		if (fabs(d) < 1.0e-12)   // 该轴上退化为常数：不在区间内则整段都在矩形外
		{
			if (p0[k] < lo[k] || p0[k] > hi[k])
				return false;
			continue;
		}
		double ta = (lo[k] - p0[k]) / d;
		double tb = (hi[k] - p0[k]) / d;
		if (ta > tb)
		{
			const double t = ta;
			ta = tb;
			tb = t;
		}
		if (ta > t0) t0 = ta;
		if (tb < t1) t1 = tb;
		if (t0 > t1)
			return false;
	}
	return true;
}

// 点是否在 XY 折线围成的区域内（射线法，奇偶规则）；折线点数 < 3 时视为不在内部
inline bool PointInPolygonXY(const gp_Pnt2d& p, const std::vector<gp_Pnt2d>& poly)
{
	if (poly.size() < 3)
		return false;
	bool inside = false;
	for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
	{
		const double yi = poly[i].Y();
		const double yj = poly[j].Y();
		if ((yi > p.Y()) != (yj > p.Y()) &&
		    p.X() < (poly[j].X() - poly[i].X()) * (p.Y() - yi) / (yj - yi) + poly[i].X())
			inside = !inside;
	}
	return inside;
}

// 台面轮廓线 / 脚线轨迹（CabinetInfo::traceSegs）与组总 box 在平面（XY）上是否交叉：
// 组总 box 的 X/Y 范围各外扩 tol，Z 轴不参与——台面在柜顶、脚线在柜底，与柜体在高度上
// 并不同高，按三维判交会全部漏判。
// filled=true 表示轮廓按围成的填充区域判定（台面轮廓线：轮廓穿矩形、轮廓顶点在矩形内、
// 矩形角点在轮廓内都算交叉）；filled=false 表示按折线判定（脚线轨迹）。
// 圆弧按角度离散成折线；轮廓 / 轨迹数据缺失（导入未提取到）时回退到模型自身包围盒
// 与组总 box 的平面范围判交。
inline bool TraceCrossesBoxXY(const std::vector<SweepPathSeg>& traceSegs,
                              bool filled,
                              const gp_Pnt& selfMin, const gp_Pnt& selfMax,
                              const gp_Pnt& gMin, const gp_Pnt& gMax, double tol)
{
	const double loX = gMin.X() - tol;
	const double hiX = gMax.X() + tol;
	const double loY = gMin.Y() - tol;
	const double hiY = gMax.Y() + tol;

	if (traceSegs.empty())
	{
		// 回退：两个包围盒的平面范围是否重叠（不看 Z）
		return selfMin.X() <= hiX && selfMax.X() >= loX &&
		       selfMin.Y() <= hiY && selfMax.Y() >= loY;
	}

	// 离散成 XY 折线：直线段取端点，圆弧按 5° 步长取样
	std::vector<gp_Pnt2d> pts;
	pts.reserve(traceSegs.size() * 4);
	for (size_t s = 0; s < traceSegs.size(); ++s)
	{
		const SweepPathSeg& seg = traceSegs[s];
		pts.push_back(gp_Pnt2d(seg.start.X(), seg.start.Y()));
		if (seg.isArc)
		{
			const gp_Vec radial(seg.arcCenter, seg.start);
			const double radius = seg.arcRadius;
			if (radial.Magnitude() >= 1.0e-9 && radius > 1.0e-9)
			{
				const gp_Vec u = radial.Normalized();
				const gp_Vec w = gp_Vec(seg.arcAxis).Crossed(u);
				const gp_Vec toEnd(seg.arcCenter, seg.end);
				double angle = atan2(toEnd.Dot(w), toEnd.Dot(u));
				// 起终点重合视为整圆；其余按有向夹角（-π, π] 的短弧离散
				if (fabs(angle) < 1.0e-9 && seg.start.Distance(seg.end) < 1.0e-9)
					angle = 2.0 * 3.14159265358979323846;
				const double stepAngle = 3.14159265358979323846 / 36.0;   // 5°
				int steps = static_cast<int>(fabs(angle) / stepAngle) + 1;
				if (steps < 2) steps = 2;
				if (steps > 72) steps = 72;
				for (int k = 1; k <= steps; ++k)
				{
					const double a = angle * static_cast<double>(k) / static_cast<double>(steps);
					const gp_Pnt p = seg.arcCenter.Translated(gp_Vec(
						(u * (radius * cos(a))) + (w * (radius * sin(a)))));
					pts.push_back(gp_Pnt2d(p.X(), p.Y()));
				}
				continue;
			}
		}
		pts.push_back(gp_Pnt2d(seg.end.X(), seg.end.Y()));
	}
	if (pts.empty())
		return false;

	// 1) 折线穿矩形 / 折线顶点落在矩形内
	for (size_t i = 0; i + 1 < pts.size(); ++i)
	{
		if (SegmentCrossesRectXY(pts[i], pts[i + 1], loX, hiX, loY, hiY))
			return true;
	}
	for (size_t i = 0; i < pts.size(); ++i)
	{
		if (pts[i].X() >= loX && pts[i].X() <= hiX &&
		    pts[i].Y() >= loY && pts[i].Y() <= hiY)
			return true;
	}
	if (!filled)
		return false;

	// 2) 填充区域：轮廓闭合后包住矩形（矩形角点在轮廓内）也算交叉。
	// 台面轮廓比柜体大一圈（外挑），轮廓线本身不穿柜体 box，会整个包住它。
	// 首末点不重合时补一条闭合边，保证围成的区域是一个环。
	std::vector<gp_Pnt2d> ring = pts;
	if (ring.front().Distance(ring.back()) > 1.0e-9)
	{
		if (SegmentCrossesRectXY(ring.back(), ring.front(), loX, hiX, loY, hiY))
			return true;
		ring.push_back(ring.front());
	}
	const gp_Pnt2d corners[4] = { gp_Pnt2d(loX, loY), gp_Pnt2d(hiX, loY),
	                              gp_Pnt2d(hiX, hiY), gp_Pnt2d(loX, hiY) };
	for (int c = 0; c < 4; ++c)
	{
		if (PointInPolygonXY(corners[c], ring))
			return true;
	}
	return false;
}

// 并查集：查找根（带路径压缩）
inline size_t FindRoot(std::vector<size_t>& parent, size_t i)
{
	while (parent[i] != i)
	{
		parent[i] = parent[parent[i]];
		i = parent[i];
	}
	return i;
}

// Cabinets 分组。规则：
//   1) 只按柜体正面区分方向：FrontPlnDir 方向相同（夹角在容差内）且 FrontPlnPt 在
//      该方向上的投影差 ≤ 300 的柜体才归入同一组，不再附加包围盒相邻校验；
//      缺少 FrontPlnDir / FrontPlnPt 的柜体无法判定方向与位置，不参与分组；
//   2) Label 含 "LT_XianTiao"（线条 / 脚线）或 "LT_TaiMianZuHe"（台面组合）的不当作柜体，
//      不参与方向分组（groupID 保持 0，不显示编号），柜体分组完成后按
//      "台面轮廓线（Prism.Outline）/ 脚线轨迹（Sweep 路径）与组总 box 在平面上是否交叉"
//      归属：台面轮廓按围成的填充区域、脚线轨迹按折线，与组总 box 的 X/Y 范围各外扩 10 判交，
//      Z 轴不参与（台面在柜顶、脚线在柜底）；
//      同一模型可同时归入多个组，记入 CabinetInfo::lineGroupIDs；
//   3) 装饰件（IsDecorationLabel，LT_ZhuangShiJian 族，含侧夹门 LT_ZhuangSJ_CeJiaMen）
//      不参与方向分组，柜体分组完成后按自身包围盒与各组总 box 的相交体积归属：
//      取相交体积最大的组，并列取组号小的；与任何组都不相交时保持 groupID = 0（不单独成组）；
//   4) 组总 box = 同组柜体（不含线条 / 台面 / 装饰件）包围盒的并集；
//      装饰件按三轴外扩 10（boxTol）求相交体积，台面 / 脚线按 X/Y 各外扩 10 求平面交叉；
//   5) 同向柜体内用并查集求连通分量，一个分量即一个组（不依赖排序次序：同一投影值上
//      先后顺序任意的柜体不会被误拆成新组）。
// 组号从 1 开始连续编号（显示为 A、B、C …）：先按方向类出现次序，再按投影值由小到大。
// 入参为导入阶段已保存的 Cabinet 数据（含轮廓 / 轨迹段）；vecShapes 不再参与判定，
// 参数保留以兼容现有调用方。
inline void CAlgorithm::GroupCabinets(std::vector<CabinetInfo>& vecCabinets,
                                      const std::vector<TopoDS_Shape>& /*vecShapes*/) {

	const double angTol  = 1.0e-6;   // 方向比较的角度容差（弧度）
	const double maxDist = 300.0;    // 同向柜体沿 FrontPlnDir 相邻投影的最大间距，超过即不同组
	const double boxTol  = 10.0;     // 与组总 box 判交的容差（装饰件三轴 / 台面脚线平面 X/Y）

	// 阶段一：区分"线条 / 台面组合""装饰件""参与方向分组的柜体"三类
	std::vector<size_t> candidates;    // 参与方向分组
	std::vector<size_t> decorations;   // 装饰件，阶段三按包围盒与组总 box 相交归属
	candidates.reserve(vecCabinets.size());
	decorations.reserve(vecCabinets.size());
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		CabinetInfo& info = vecCabinets[i];
		info.groupID = 0;
		info.isLine = IsNonCabinetLabel(info.label);
		info.lineGroupIDs.clear();
		if (info.isLine)
			continue;
		if (IsDecorationLabel(info.label))
		{
			decorations.push_back(i);
			continue;
		}
		if (!info.hasFrontDir || !info.hasFrontPt)
			continue;
		candidates.push_back(i);
	}

	// 方向类：方向相同的柜体放入同一类，类的次序按首次出现顺序
	std::vector<gp_Dir> vecClassDirs;
	std::vector<std::vector<size_t> > vecClasses;
	for (size_t c = 0; c < candidates.size(); ++c)
	{
		const size_t idx = candidates[c];
		size_t k = 0;
		for (; k < vecClassDirs.size(); ++k)
		{
			if (vecCabinets[idx].frontDir.IsEqual(vecClassDirs[k], angTol))
				break;
		}
		if (k == vecClassDirs.size())
		{
			vecClassDirs.push_back(vecCabinets[idx].frontDir);
			vecClasses.push_back(std::vector<size_t>());
		}
		vecClasses[k].push_back(idx);
	}

	// 类内分组：两个柜体"同排"当且仅当 前平面投影差 ≤ maxDist（只看正面，不加包围盒校验）；
	// 用并查集求连通分量，一个分量即一个组。这样不依赖排序次序：同一投影值上先后顺序
	// 任意的柜体（例如底柜/吊柜投影值相同）不会因为"先来的成员不在旁边"而被误拆成新组。
	// 组号按分量内最小投影值、最小下标排序后依次分配，保持沿排方向从小到大编号。
	int nextGroupID = 1;
	for (size_t k = 0; k < vecClasses.size(); ++k)
	{
		const gp_Dir& dir = vecClassDirs[k];
		const size_t n = vecClasses[k].size();
		std::vector<std::pair<double, size_t> > vecOrdered;
		vecOrdered.reserve(n);
		for (size_t c = 0; c < n; ++c)
		{
			const size_t idx = vecClasses[k][c];
			const double t = vecCabinets[idx].frontPt.XYZ().Dot(dir.XYZ());
			vecOrdered.push_back(std::make_pair(t, idx));
		}
		std::sort(vecOrdered.begin(), vecOrdered.end());

		std::vector<size_t> parent(n);
		for (size_t i = 0; i < n; ++i)
			parent[i] = i;
		for (size_t i = 0; i < n; ++i)
		{
			for (size_t j = i + 1; j < n; ++j)
			{
				if (fabs(vecOrdered[i].first - vecOrdered[j].first) > maxDist)
					continue;
				const size_t ra = FindRoot(parent, i);
				const size_t rb = FindRoot(parent, j);
				if (ra != rb)
					parent[rb] = ra;
			}
		}

		// 收集连通分量（同一分量内成员用 vecOrdered 的下标表示）
		std::vector<std::vector<size_t> > vecComps;
		for (size_t i = 0; i < n; ++i)
		{
			const size_t r = FindRoot(parent, i);
			size_t c = 0;
			for (; c < vecComps.size(); ++c)
			{
				if (FindRoot(parent, vecComps[c][0]) == r)
					break;
			}
			if (c == vecComps.size())
				vecComps.push_back(std::vector<size_t>());
			vecComps[c].push_back(i);
		}

		// 分量排序键：最小投影值、最小柜体下标
		std::vector<double> compMinT(vecComps.size(), 0.0);
		std::vector<size_t> compMinIdx(vecComps.size(), 0);
		for (size_t c = 0; c < vecComps.size(); ++c)
		{
			double minT = 1.0e300;
			size_t minIdx = vecCabinets.size();
			for (size_t m = 0; m < vecComps[c].size(); ++m)
			{
				const size_t pos = vecComps[c][m];
				if (vecOrdered[pos].first < minT) minT = vecOrdered[pos].first;
				if (vecOrdered[pos].second < minIdx) minIdx = vecOrdered[pos].second;
			}
			compMinT[c] = minT;
			compMinIdx[c] = minIdx;
		}
		std::vector<size_t> compOrder(vecComps.size());
		for (size_t c = 0; c < compOrder.size(); ++c)
			compOrder[c] = c;
		std::sort(compOrder.begin(), compOrder.end(),
		          [&](size_t a, size_t b) {
			          if (compMinT[a] != compMinT[b])
				          return compMinT[a] < compMinT[b];
			          return compMinIdx[a] < compMinIdx[b];
		          });

		for (size_t c = 0; c < compOrder.size(); ++c)
		{
			const int gid = nextGroupID++;
			const std::vector<size_t>& members = vecComps[compOrder[c]];
			for (size_t m = 0; m < members.size(); ++m)
				vecCabinets[vecOrdered[members[m]].second].groupID = gid;
		}
	}

	// 阶段二：组总 box = 同组柜体包围盒的并集。此时线条 / 台面组合与装饰件的 groupID 仍为 0，
	// 因此组总 box 天然只统计柜体（符合"同一组柜体的最大包围盒"口径）。
	const int groupCount = nextGroupID - 1;
	if (groupCount <= 0)
		return;

	std::vector<gp_Pnt> vecGroupMin(groupCount + 1);
	std::vector<gp_Pnt> vecGroupMax(groupCount + 1);
	std::vector<bool>   vecHasGroupBox(groupCount + 1, false);
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		const CabinetInfo& cab = vecCabinets[i];
		if (cab.groupID <= 0 || cab.groupID > groupCount || !cab.hasBox)
			continue;
		if (!vecHasGroupBox[cab.groupID])
		{
			vecGroupMin[cab.groupID] = cab.boxMin;
			vecGroupMax[cab.groupID] = cab.boxMax;
			vecHasGroupBox[cab.groupID] = true;
			continue;
		}
		gp_Pnt& mn = vecGroupMin[cab.groupID];
		gp_Pnt& mx = vecGroupMax[cab.groupID];
		if (cab.boxMin.X() < mn.X()) mn.SetX(cab.boxMin.X());
		if (cab.boxMin.Y() < mn.Y()) mn.SetY(cab.boxMin.Y());
		if (cab.boxMin.Z() < mn.Z()) mn.SetZ(cab.boxMin.Z());
		if (cab.boxMax.X() > mx.X()) mx.SetX(cab.boxMax.X());
		if (cab.boxMax.Y() > mx.Y()) mx.SetY(cab.boxMax.Y());
		if (cab.boxMax.Z() > mx.Z()) mx.SetZ(cab.boxMax.Z());
	}

	// 阶段三：装饰件归属。逐组与组总 box 求自身包围盒的相交体积，取体积最大的组；
	// 严格大于才替换，故并列时保留组号小的。与任何组都不相交（体积为 0）时保持 groupID = 0。
	for (size_t d = 0; d < decorations.size(); ++d)
	{
		const size_t idx = decorations[d];
		const CabinetInfo& deco = vecCabinets[idx];
		if (!deco.hasBox)
			continue;
		double bestVolume = 0.0;
		int bestGroup = 0;
		for (int g = 1; g <= groupCount; ++g)
		{
			if (!vecHasGroupBox[g])
				continue;
			const double volume = BoxOverlapVolume(deco.boxMin, deco.boxMax,
			                                       vecGroupMin[g], vecGroupMax[g], boxTol);
			if (volume > bestVolume)
			{
				bestVolume = volume;
				bestGroup = g;
			}
		}
		vecCabinets[idx].groupID = bestGroup;
	}

	// 阶段四：线条 / 台面组合归属。用导入阶段提取的台面轮廓线（Prism.Outline）/
	// 脚线轨迹（Sweep 路径）与各组总 box 在平面（XY）上判交：交叉即归入该组，
	// 同一模型可同时属于多个组，记录在 lineGroupIDs 中；groupID 保持 0，因此编号显示
	// （及按 groupID 取组内几何的功能）都不会把它们算进去。台面轮廓按围成的填充区域判定
	// （轮廓外挑包住柜体 box 也算），脚线轨迹按折线判定；Z 轴不参与（台面在柜顶、
	// 脚线在柜底）。轮廓 / 轨迹缺失时 TraceCrossesBoxXY 内部回退到自身包围盒平面判交。
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		CabinetInfo& line = vecCabinets[i];
		if (!line.isLine || !line.hasBox)
			continue;
		const bool filled = line.label.find("LT_TaiMianZuHe") != std::string::npos;
		for (int g = 1; g <= groupCount; ++g)
		{
			if (!vecHasGroupBox[g])
				continue;
			if (!TraceCrossesBoxXY(line.traceSegs, filled, line.boxMin, line.boxMax,
			                       vecGroupMin[g], vecGroupMax[g], boxTol))
				continue;
			line.lineGroupIDs.push_back(g);
		}
	}
}

// 侧向柜体收集（详见类内声明）。判定流程：
//   1) 组内成员（排除线条 LT_XianTiao、台面组合 LT_TaiMianZuHe 与 LT_ZhuangShiJian 装饰件，
//      与"哪些东西能算侧向柜体"口径一致）在组视图坐标系下求三轴区间：
//      视图 X（屏幕左右）外扩 100，视图 Y（屏幕上下）取并集，视图 Z（深度、+projDir 朝观察者）
//      取成员实际进深区间并沿 +projDir 外扩 100。注意深度不能用"仅前平面"的窄带：
//      方向垂直的侧向柜体在组法向上的跨距就是它自己的进深/宽度，通常整个落在组前平面之后，
//      只按前平面取带会把真正相邻的侧向柜体全部漏掉；
//   2) 遍历其他柜体：方向与组正方向不平行（同向、反向都排除）、
//      包围盒三轴区间与该区间全部重叠，且与组内某个成员的包围盒平面间距（XY）不超过 100
//      （邻接约束：仅"投影上落在组旁边"不够，实体的平面位置也必须相邻——这一条才是
//      把"被错分组撑大的组 box 里的远处柜体"排除掉的关键），
//      即判定为侧向柜体（线条 / 台面组合 / 装饰件、无方向/无包围盒的柜体跳过）。
inline void CAlgorithm::CollectSideCabinets(const std::vector<CabinetInfo>& vecCabinets,
                                            int groupID,
                                            const gp_Dir& projDir,
                                            const gp_Dir& viewUp,
                                            std::vector<SideCabinetBox2D>& outBoxes)
{
	outBoxes.clear();
	const double angTol      = 1.0e-6;   // 方向比较容差（弧度）
	const double expand      = 100.0;    // 视图左右各外扩量
	const double expandFront = 100.0;    // 深度方向沿 +projDir（朝观察者一侧）的外扩量
	const double adjacentTol = 100.0;    // 侧向柜体到组内某成员包围盒的最大平面间距
	// 装饰件（封板 / 侧夹门等）不参与侧向柜体收集；分组时侧夹门按包围盒并入组的逻辑不受影响
	const char*  decoTag = "LT_ZhuangShiJian";

	// 视图 X（屏幕左右）= viewUp × projDir，与 HLR 投影器坐标系一致
	gp_Vec xVec = gp_Vec(viewUp).Crossed(gp_Vec(projDir));
	if (xVec.Magnitude() < 1.0e-9)
		return;
	const gp_Dir viewX(xVec);
	// 组正方向 = 组内多数柜体的 FrontPlnDir（按文件内容原样使用，导入不改写）。
	// projDir 是 HLR 投影方向（Z 轴指向观察者，即相机一侧），故两者同向。
	const gp_Dir groupDir = projDir;

	// 组总 box：三轴都取成员包围盒并集（仅含有包围盒的组内柜体；
	// 线条 / 台面组合 / 装饰件不计入——与"哪些东西能算侧向柜体"口径一致）
	double gMin[3] = { 0.0, 0.0, 0.0 };
	double gMax[3] = { 0.0, 0.0, 0.0 };
	bool hasGroupBox = false;
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		const CabinetInfo& cab = vecCabinets[i];
		if (cab.groupID != groupID || !cab.hasBox)
			continue;
		if (IsNonCabinetLabel(cab.label))   // 线条 / 台面组合不参与组总 box 计算
			continue;
		if (cab.label.find(decoTag) != std::string::npos)   // 装饰件与侧向判定口径一致，不计入
			continue;
		double mn[3], mx[3];
		CabinetBoxInView(cab, viewX, viewUp, projDir, mn, mx);
		if (!hasGroupBox)
		{
			for (int k = 0; k < 3; ++k)
			{
				gMin[k] = mn[k];
				gMax[k] = mx[k];
			}
			hasGroupBox = true;
			continue;
		}
		for (int k = 0; k < 3; ++k)
		{
			if (mn[k] < gMin[k]) gMin[k] = mn[k];
			if (mx[k] > gMax[k]) gMax[k] = mx[k];
		}
	}
	if (!hasGroupBox)
		return;
	gMin[0] -= expand;              // 视图左右各外扩 100
	gMax[0] += expand;
	gMax[2] += expandFront;         // 深度只朝观察者一侧（+projDir）外扩 100

	// 其他方向、投影落在组旁边、且与本组实体相邻的柜体
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		const CabinetInfo& cab = vecCabinets[i];
		if (cab.groupID == groupID)          // 本组柜体不重复收集
			continue;
		if (!cab.hasBox || !cab.hasFrontDir) // 无法判定方向或位置的柜体跳过
			continue;
		if (IsNonCabinetLabel(cab.label))    // 线条 / 台面组合不当作柜体
			continue;
		if (cab.label.find(decoTag) != std::string::npos)   // 封板 / 侧夹门等装饰件不算侧向柜体
			continue;
		if (cab.frontDir.IsParallel(groupDir, angTol))   // 同向 / 反向（平行）都不是侧向
			continue;

		double mn[3], mx[3];
		CabinetBoxInView(cab, viewX, viewUp, projDir, mn, mx);
		bool crossed = true;
		for (int k = 0; k < 3; ++k)
		{
			if (mn[k] > gMax[k] || mx[k] < gMin[k])
			{
				crossed = false;
				break;
			}
		}
		if (!crossed)
			continue;

		// 邻接约束：必须贴近组内某个成员（投影落点不再足以判定侧向）
		bool adjacent = false;
		for (size_t m = 0; m < vecCabinets.size() && !adjacent; ++m)
		{
			const CabinetInfo& member = vecCabinets[m];
			if (member.groupID != groupID || !member.hasBox)
				continue;
			if (IsNonCabinetLabel(member.label))
				continue;
			if (member.label.find(decoTag) != std::string::npos)
				continue;
			if (BoxGapXY(cab.boxMin, cab.boxMax, member.boxMin, member.boxMax) <= adjacentTol)
				adjacent = true;
		}
		if (!adjacent)
			continue;

		SideCabinetBox2D box;
		box.cabinetIndex = i;
		box.minX = mn[0];
		box.maxX = mx[0];
		box.minY = mn[1];
		box.maxY = mx[1];
		outBoxes.push_back(box);
	}
}
