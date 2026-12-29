#pragma once
#include "Tests.h"
#include <gp_Vec3f.hxx>
#include <gp_Vec.hxx>
#include <BRep_Builder.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <TopoDS_Compound.hxx>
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
	// Cabinets 分组：按前置平面对柜体分组，组号写回 CabinetInfo::groupID（0=不参与分组）；
	// 线条（LT_XianTiao）与台面组合（LT_TaiMianZuHe）在柜体与装饰件分组完成后按实体最短距离
	// （BRepExtrema_DistShapeShape）与组内柜体求交归属，可属于多个组；二者规则一致。
	// vecShapes 为导入结果的几何，按 CabinetInfo::shapeBegin / shapeEnd 取各柜体实体；
	// 几何缺失（shapeBegin == shapeEnd）时该对象回退到包围盒判定。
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
// 线条（LT_XianTiao）与台面组合（LT_TaiMianZuHe）规则完全一致——不参与方向分组
// （groupID 恒为 0）、不参与侧向柜体收集；其几何不参与组内 HLR 投影，
// 立面图中按各自包围盒单独绘制矩形轮廓 + 45° 斜线填充（按 lineGroupIDs 归属到组）。
inline bool IsNonCabinetLabel(const std::string& label)
{
	return label.find("LT_XianTiao") != std::string::npos ||
	       label.find("LT_TaiMianZuHe") != std::string::npos;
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

// 两个轴对齐包围盒是否交叉：tol 为容差（三个轴上的间距都不超过 tol 时也认为交叉）
inline bool BoxCrossedTol(const gp_Pnt& aMin, const gp_Pnt& aMax,
                          const gp_Pnt& bMin, const gp_Pnt& bMax, double tol)
{
	return (aMin.X() - tol <= bMax.X() && aMax.X() + tol >= bMin.X()) &&
	       (aMin.Y() - tol <= bMax.Y() && aMax.Y() + tol >= bMin.Y()) &&
	       (aMin.Z() - tol <= bMax.Z() && aMax.Z() + tol >= bMin.Z());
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

// 两个轴对齐包围盒在三维空间内的最小间距（相交或相接为 0）。
inline double BoxGap3D(const gp_Pnt& aMin, const gp_Pnt& aMax,
                       const gp_Pnt& bMin, const gp_Pnt& bMax)
{
	double dx = 0.0, dy = 0.0, dz = 0.0;
	if (aMin.X() - bMax.X() > dx) dx = aMin.X() - bMax.X();
	if (bMin.X() - aMax.X() > dx) dx = bMin.X() - aMax.X();
	if (aMin.Y() - bMax.Y() > dy) dy = aMin.Y() - bMax.Y();
	if (bMin.Y() - aMax.Y() > dy) dy = bMin.Y() - aMax.Y();
	if (aMin.Z() - bMax.Z() > dz) dz = aMin.Z() - bMax.Z();
	if (bMin.Z() - aMax.Z() > dz) dz = bMin.Z() - aMax.Z();
	return std::sqrt(dx * dx + dy * dy + dz * dz);
}

// 把 [begin, end) 区间的几何合成一个复合体，作为"一个柜体 / 一个线条模型的实体"参与判交。
// 空形状跳过；区间内没有有效几何时返回空形状，调用方据此回退包围盒判定。
inline TopoDS_Shape MakeShapeCompound(const std::vector<TopoDS_Shape>& vecShapes,
                                      size_t begin, size_t end)
{
	if (begin >= end || begin >= vecShapes.size())
		return TopoDS_Shape();
	if (end > vecShapes.size())
		end = vecShapes.size();

	TopoDS_Compound comp;
	BRep_Builder builder;
	builder.MakeCompound(comp);
	size_t added = 0;
	for (size_t i = begin; i < end; ++i)
	{
		if (vecShapes[i].IsNull())
			continue;
		builder.Add(comp, vecShapes[i]);
		++added;
	}
	if (added == 0)
		return TopoDS_Shape();
	return comp;
}

// 两个实体之间的最短距离（体积相交 / 贴合时为 0）。几何缺失或计算失败返回 false，
// 调用方据此回退到包围盒判定。
inline bool ShapeDistance(const TopoDS_Shape& a, const TopoDS_Shape& b, double& dist)
{
	if (a.IsNull() || b.IsNull())
		return false;
	BRepExtrema_DistShapeShape dss(a, b);
	dss.Perform();
	if (!dss.IsDone() || dss.NbSolution() <= 0)
		return false;
	dist = dss.Value();
	return true;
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
//   1) Label 含 "LT_XianTiao"（线条）或 "LT_TaiMianZuHe"（台面组合）的不当作柜体，
//      不参与方向分组（groupID 保持 0，不显示编号），两者规则一致，
//      在柜体与装饰件分组完成后按实体求交归属（见 6）；
//   2) Label 含 "LT_ZhuangSJ_CeJiaMen" 的侧夹门不参与方向分组，分组结束后按包围盒交叉补入（见 4）；
//   3) FrontPlnDir 方向相同（夹角在容差内）的 Cabinet 才可能同组，
//      缺少 FrontPlnDir / FrontPlnPt 的柜体无法判定方向与位置，同样不参与分组；
//   4) 同向柜体按 FrontPlnPt 在 FrontPlnDir 上的投影排序；两个柜体算"同排"需要同时满足
//      前平面投影差 ≤ 300 与包围盒平面间距（XY）≤ 300，同排关系取连通分量即为一个组
//      （前平面点对得上、实体却相距很远的柜体不会被并进别的排）；
//   5) 侧夹门与组内任一柜体的包围盒交叉（容差 10）则并入该组（组号小的优先），
//      与任何组都不交叉时单独生成一个新组；
//   6) 线条 / 台面组合归属：组总 box（组内全部柜体包围盒的并集）沿世界 -Z 向下延伸 100
//      作为粗筛，再用实体最短距离判交（BRepExtrema_DistShapeShape）：与组内任一柜体实体的
//      距离 ≤ 100 才归入该组。L 型台面 / 脚线的包围盒会伸进别的组的凹口，按包围盒会假相交，
//      按实际体积并不相交，故必须做实体判定。同一模型可同时归入多个组，故记入
//      CabinetInfo::lineGroupIDs，groupID 仍为 0（编号显示忽略线条与台面组合）。
// 组号从 1 开始连续编号（显示为 A、B、C …）：先按方向类出现次序，再按投影值由小到大。
// 入参为导入阶段已保存的 Cabinet 数据与几何，算法本身不读取任何文件。
inline void CAlgorithm::GroupCabinets(std::vector<CabinetInfo>& vecCabinets,
                                      const std::vector<TopoDS_Shape>& vecShapes) {

	const double angTol   = 1.0e-6;   // 方向比较的角度容差（弧度）
	const double maxDist  = 300.0;    // 同向柜体沿 FrontPlnDir 相邻投影的最大间距，超过即不同组
	const double boxGapMax = 300.0;   // 同组柜体包围盒之间允许的最大间距（相邻校验）
	const double boxTol   = 10.0;     // 侧夹门与组内柜体包围盒的交叉容差
	const double lineDown = 100.0;    // 线条/台面组合归属判定：组总 box 向下（世界 -Z）的延伸量
	const char*  doorTag  = "LT_ZhuangSJ_CeJiaMen";
	const char*  decoLabel = "LT_ZhuangShiJian";   // 装饰件（封板 / 装饰板 / 侧夹门等）标签前缀

	// 阶段一：区分"线条/台面组合""侧夹门""参与方向分组"三类柜体
	std::vector<size_t> candidates;   // 参与方向分组
	std::vector<size_t> sideDoors;    // 侧夹门，阶段二按包围盒交叉补入
	candidates.reserve(vecCabinets.size());
	sideDoors.reserve(vecCabinets.size());
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		CabinetInfo& info = vecCabinets[i];
		info.groupID = 0;
		info.isLine = IsNonCabinetLabel(info.label);
		info.lineGroupIDs.clear();
		if (info.isLine)
			continue;
		if (info.label.find(doorTag) != std::string::npos)
		{
			sideDoors.push_back(i);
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

	// 类内分组：两个柜体"同排"当且仅当 前平面投影差 ≤ maxDist 且 平面包围盒间距 ≤ boxGapMax；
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
				const CabinetInfo& a = vecCabinets[vecOrdered[i].second];
				const CabinetInfo& b = vecCabinets[vecOrdered[j].second];
				// 装饰件（封板 / 装饰板等）是贴在排面上的薄板，"同排"只按前平面距离判断：
				// 它们的包围盒只是一条窄条，参与实体相邻校验会把同一墙面上的贴板拆成多个组，
				// 多出只含装饰件的图幅
				const bool aDeco = a.label.find(decoLabel) != std::string::npos;
				const bool bDeco = b.label.find(decoLabel) != std::string::npos;
				if (a.hasBox && b.hasBox && !aDeco && !bDeco &&
				    BoxGapXY(a.boxMin, a.boxMax, b.boxMin, b.boxMax) > boxGapMax)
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

	// 阶段二：侧夹门按包围盒交叉补入已有的组；与任何组都不交叉时单独成组。
	// 优先补入"含实际柜体"的组：装饰板（正面装饰板等）单独成组时，侧夹门跟着装饰板走会把
	// 该装饰组撑成一个看着像整排的组，并让线条 / 台面也误挂到该组上。
	std::vector<bool> vecGroupHasCabinet(nextGroupID + 1, false);
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		const CabinetInfo& cab = vecCabinets[i];
		if (cab.groupID > 0 && cab.groupID < static_cast<int>(vecGroupHasCabinet.size()) &&
		    cab.label.find(decoLabel) == std::string::npos)
			vecGroupHasCabinet[cab.groupID] = true;
	}
	for (size_t s = 0; s < sideDoors.size(); ++s)
	{
		const size_t doorIdx = sideDoors[s];
		const CabinetInfo& door = vecCabinets[doorIdx];

		// 按组号从小到大查找第一个与组内任一柜体包围盒交叉的组（第一轮只找含实际柜体的组）
		int matched = 0;
		for (int pass = 0; pass < 2 && matched == 0 && door.hasBox; ++pass)
		{
			for (int g = 1; g < nextGroupID && matched == 0; ++g)
			{
				// 组号可能因前面的侧夹门单独成组而超过 vecGroupHasCabinet 的范围，
				// 第一轮只认"含实际柜体"的组，越界组号一律按不含柜体处理
				if (pass == 0 && (g >= static_cast<int>(vecGroupHasCabinet.size()) ||
				                  !vecGroupHasCabinet[g]))
					continue;
				for (size_t i = 0; i < vecCabinets.size(); ++i)
				{
					const CabinetInfo& member = vecCabinets[i];
					if (member.groupID != g || !member.hasBox)
						continue;
					if (BoxCrossedTol(door.boxMin, door.boxMax, member.boxMin, member.boxMax, boxTol))
					{
						matched = g;
						break;
					}
				}
			}
		}
		// 找不到可归属的组：单独生成一个新组。
		// 组号增长后同步扩容标志数组，保证新组号始终落在数组范围内
		// （数组最初按阶段一结束时的组数一次性分配，扩容前新组号会越界）。
		if (matched == 0)
		{
			matched = nextGroupID++;
			if (static_cast<int>(vecGroupHasCabinet.size()) <= matched)
				vecGroupHasCabinet.resize(matched + 1, false);
		}
		vecCabinets[doorIdx].groupID = matched;
	}

	// 阶段三：线条 / 台面组合归属。柜体与装饰件分组完成后，逐组求组总 box（组内全部柜体
	// 包围盒的并集），沿世界 -Z 向下延伸 100 后与线条/台面组合包围盒做粗筛；
	// 粗筛通过后再按实体求交：与组内任一柜体实体的最短距离 ≤ 100 即归入该组。
	// 台面 / 脚线常是 L 型，其包围盒会伸进别的组的凹口（按包围盒假相交），按实际体积并不相交，
	// 所以归属必须由实体判定给出，包围盒只用来提前排除明显无关的组。
	// 同一模型可同时属于多个组，记录在 lineGroupIDs 中；线条/台面组合的 groupID 保持 0，
	// 因此编号显示（及按 groupID 取组内几何的功能）都不会把它们算进去。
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

	// 各柜体（含线条 / 台面组合）的实体：按 shapeBegin / shapeEnd 从导入几何合成复合体。
	// 同一模型会同时用作"柜体侧"和"线条侧"，故一次性建好复用；无几何的保持空形状。
	std::vector<TopoDS_Shape> vecCabinetSolid(vecCabinets.size());
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		const CabinetInfo& cab = vecCabinets[i];
		vecCabinetSolid[i] = MakeShapeCompound(vecShapes, cab.shapeBegin, cab.shapeEnd);
	}

	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		CabinetInfo& line = vecCabinets[i];
		if (!line.isLine || !line.hasBox)
			continue;
		const TopoDS_Shape& lineSolid = vecCabinetSolid[i];
		for (int g = 1; g <= groupCount; ++g)
		{
			if (!vecHasGroupBox[g])
				continue;
			// 组总 box 向下延伸 100：只降低 Z 向最小角点
			const gp_Pnt gMin(vecGroupMin[g].X(), vecGroupMin[g].Y(), vecGroupMin[g].Z() - lineDown);
			if (!BoxCrossedTol(line.boxMin, line.boxMax, gMin, vecGroupMax[g], 0.0))
				continue;

			// 实体判定：与组内任一柜体的最短距离 ≤ lineDown（容差，容忍脚线与柜体底面之间的缝隙）。
			// 线条或组内柜体缺少几何时无法求实体距离，回退到上面包围盒相交的结果（assign = true）。
			bool assign = true;
			if (!lineSolid.IsNull())
			{
				bool hasMemberSolid = false;
				bool hit = false;
				for (size_t m = 0; m < vecCabinets.size() && !hit; ++m)
				{
					const CabinetInfo& member = vecCabinets[m];
					if (member.groupID != g || !member.hasBox)
						continue;
					const TopoDS_Shape& memberSolid = vecCabinetSolid[m];
					if (memberSolid.IsNull())
						continue;
					hasMemberSolid = true;
					// 包围盒三维间距已超过容差时实体距离不可能更近，省掉一次实体求距
					if (BoxGap3D(line.boxMin, line.boxMax, member.boxMin, member.boxMax) > lineDown)
						continue;
					double dist = 0.0;
					if (ShapeDistance(lineSolid, memberSolid, dist) && dist <= lineDown)
						hit = true;
				}
				if (hasMemberSolid)
					assign = hit;
			}
			if (assign)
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
	// 组正方向 = 正面外法向、指向观察者。projDir 是 HLR 投影方向（Z 轴指向观察者，
	// 即相机一侧），导入阶段已把 FrontPlnDir 归一化为同一语义，故两者同向。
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
