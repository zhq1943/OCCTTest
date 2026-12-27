#pragma once
#include "Tests.h"
#include <gp_Vec3f.hxx>
#include <gp_Vec.hxx>
#include <algorithm>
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
	// 线条（LT_XianTiao）与台面组合（LT_TaiMianZuHe）在柜体与装饰件分组完成后按组总 box
	// 相交归属，可属于多个组；二者规则一致
	static void GroupCabinets(std::vector<CabinetInfo>& vecCabinets);
	// 侧向柜体收集：用"组总 box 沿组视图左右方向各外扩 100、并沿 +projDir（组正方向、
	// 朝观察者一侧）外扩 100"的新 box，
	// 找出方向与本组不同、且包围盒与该 box 相交的柜体（LT_XianTiao 线条、
	// LT_TaiMianZuHe 台面组合与 LT_ZhuangShiJian 装饰件忽略）。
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

// Cabinets 分组。规则：
//   1) Label 含 "LT_XianTiao"（线条）或 "LT_TaiMianZuHe"（台面组合）的不当作柜体，
//      不参与方向分组（groupID 保持 0，不显示编号），两者规则一致，
//      在柜体与装饰件分组完成后按组总 box 相交归属（见 6）；
//   2) Label 含 "LT_ZhuangSJ_CeJiaMen" 的侧夹门不参与方向分组，分组结束后按包围盒交叉补入（见 4）；
//   3) FrontPlnDir 方向相同（夹角在容差内）的 Cabinet 才可能同组，
//      缺少 FrontPlnDir / FrontPlnPt 的柜体无法判定方向与位置，同样不参与分组；
//   4) 同向柜体按 FrontPlnPt 在 FrontPlnDir 上的投影排序，相邻投影间距大于 300 即分为两组；
//   5) 侧夹门与组内任一柜体的包围盒交叉（容差 10）则并入该组（组号小的优先），
//      与任何组都不交叉时单独生成一个新组；
//   6) 线条 / 台面组合归属：组总 box（组内全部柜体包围盒的并集）沿世界 -Z 向下延伸 100
//      后与线条/台面组合包围盒相交，则把它归入该组；同一模型可同时归入多个组，故记入
//      CabinetInfo::lineGroupIDs，groupID 仍为 0（编号显示忽略线条与台面组合）。
// 组号从 1 开始连续编号（显示为 A、B、C …）：先按方向类出现次序，再按投影值由小到大。
// 入参为导入阶段已保存的 Cabinet 数据，算法本身不读取任何文件。
inline void CAlgorithm::GroupCabinets(std::vector<CabinetInfo>& vecCabinets) {

	const double angTol   = 1.0e-6;   // 方向比较的角度容差（弧度）
	const double maxDist  = 300.0;    // 同向柜体沿 FrontPlnDir 相邻投影的最大间距，超过即不同组
	const double boxTol   = 10.0;     // 侧夹门与组内柜体包围盒的交叉容差
	const double lineDown = 100.0;    // 线条/台面组合归属判定：组总 box 向下（世界 -Z）的延伸量
	const char*  doorTag  = "LT_ZhuangSJ_CeJiaMen";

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

	// 每类内按投影值排序，相邻间距超过阈值即开新组
	int nextGroupID = 1;
	for (size_t k = 0; k < vecClasses.size(); ++k)
	{
		const gp_Dir& dir = vecClassDirs[k];
		std::vector<std::pair<double, size_t> > vecOrdered;
		vecOrdered.reserve(vecClasses[k].size());
		for (size_t c = 0; c < vecClasses[k].size(); ++c)
		{
			const size_t idx = vecClasses[k][c];
			const double t = vecCabinets[idx].frontPt.XYZ().Dot(dir.XYZ());
			vecOrdered.push_back(std::make_pair(t, idx));
		}
		std::sort(vecOrdered.begin(), vecOrdered.end());

		int    groupID = 0;
		double lastT   = 0.0;
		for (size_t c = 0; c < vecOrdered.size(); ++c)
		{
			if (groupID == 0 || vecOrdered[c].first - lastT > maxDist)
				groupID = nextGroupID++;
			lastT = vecOrdered[c].first;
			vecCabinets[vecOrdered[c].second].groupID = groupID;
		}
	}

	// 阶段二：侧夹门按包围盒交叉补入已有的组；与任何组都不交叉时单独成组
	for (size_t s = 0; s < sideDoors.size(); ++s)
	{
		const size_t doorIdx = sideDoors[s];
		const CabinetInfo& door = vecCabinets[doorIdx];

		// 按组号从小到大查找第一个与组内任一柜体包围盒交叉的组
		int matched = 0;
		for (int g = 1; g < nextGroupID && matched == 0 && door.hasBox; ++g)
		{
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
		// 找不到可归属的组：单独生成一个新组
		if (matched == 0)
			matched = nextGroupID++;
		vecCabinets[doorIdx].groupID = matched;
	}

	// 阶段三：线条 / 台面组合归属。柜体与装饰件分组完成后，逐组求组总 box（组内全部柜体
	// 包围盒的并集），沿世界 -Z 向下延伸 100 后与线条/台面组合包围盒做相交判断：相交即归入该组。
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

	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		CabinetInfo& line = vecCabinets[i];
		if (!line.isLine || !line.hasBox)
			continue;
		for (int g = 1; g <= groupCount; ++g)
		{
			if (!vecHasGroupBox[g])
				continue;
			// 组总 box 向下延伸 100：只降低 Z 向最小角点
			const gp_Pnt gMin(vecGroupMin[g].X(), vecGroupMin[g].Y(), vecGroupMin[g].Z() - lineDown);
			if (BoxCrossedTol(line.boxMin, line.boxMax, gMin, vecGroupMax[g], 0.0))
				line.lineGroupIDs.push_back(g);
		}
	}
}

// 侧向柜体收集（详见类内声明）。判定流程：
//   1) 组总 box（组内全部柜体包围盒的并集）在组视图坐标系下求三轴区间；
//   2) 该区间沿视图 X（屏幕左右）各外扩 100，并沿视图 Z 的 +projDir 方向（组正方向、
//      即正面外法向，朝观察者/相机一侧）再外扩 100；
//   3) 遍历其他柜体：方向与组正方向不同、包围盒三轴区间与该外扩区间全部重叠，
//      即判定为侧向柜体（线条 LT_XianTiao、台面组合 LT_TaiMianZuHe 与 LT_ZhuangShiJian
//      装饰件、无方向/无包围盒的柜体跳过）。
inline void CAlgorithm::CollectSideCabinets(const std::vector<CabinetInfo>& vecCabinets,
                                            int groupID,
                                            const gp_Dir& projDir,
                                            const gp_Dir& viewUp,
                                            std::vector<SideCabinetBox2D>& outBoxes)
{
	outBoxes.clear();
	const double angTol = 1.0e-6;   // 方向比较容差（弧度）
	const double expand = 100.0;    // 组总 box 沿视图左右 / 正方向外侧的外扩量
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

	// 组总 box 的视图坐标三轴区间（仅含有包围盒的组内柜体）
	double gMin[3] = { 0.0, 0.0, 0.0 };
	double gMax[3] = { 0.0, 0.0, 0.0 };
	bool hasGroupBox = false;
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		const CabinetInfo& cab = vecCabinets[i];
		if (cab.groupID != groupID || !cab.hasBox)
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
	gMax[2] += expand;              // 视图 Z 的 +projDir 方向再外扩 100（朝观察者一侧）

	// 其他方向、且与外扩后的组总 box 三轴区间都重叠的柜体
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
		if (cab.frontDir.IsEqual(groupDir, angTol))   // 同向柜体不属于侧向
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

		SideCabinetBox2D box;
		box.cabinetIndex = i;
		box.minX = mn[0];
		box.maxX = mx[0];
		box.minY = mn[1];
		box.maxY = mx[1];
		outBoxes.push_back(box);
	}
}
