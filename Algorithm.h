#pragma once
#include "Tests.h"
#include <gp_Vec3f.hxx>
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
class CAlgorithm {
public:
	CAlgorithm() {};
	~CAlgorithm() {};

	static void GroupBoxByLDir(std::vector<JsonWireItem>& vecWriteItems);
	static void MoveBoxNoCrossed(std::vector<TxtBoxInfo>& vecAllBoxes);
	// Cabinets 分组：按前置平面对柜体分组，组号写回 CabinetInfo::groupID（0=不参与分组）
	static void GroupCabinets(std::vector<CabinetInfo>& vecCabinets);
};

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
//   1) Label 含 "LT_XianTiao" 的 Cabinet 不参与分组（groupID 保持 0）；
//   2) Label 含 "LT_ZhuangSJ_CeJiaMen" 的侧夹门不参与方向分组，分组结束后按包围盒交叉补入（见 4）；
//   3) FrontPlnDir 方向相同（夹角在容差内）的 Cabinet 才可能同组，
//      缺少 FrontPlnDir / FrontPlnPt 的柜体无法判定方向与位置，同样不参与分组；
//   4) 同向柜体按 FrontPlnPt 在 FrontPlnDir 上的投影排序，相邻投影间距大于 300 即分为两组；
//   5) 侧夹门与组内任一柜体的包围盒交叉（容差 10）则并入该组（组号小的优先），
//      与任何组都不交叉时单独生成一个新组。
// 组号从 1 开始连续编号（显示为 A、B、C …）：先按方向类出现次序，再按投影值由小到大。
// 入参为导入阶段已保存的 Cabinet 数据，算法本身不读取任何文件。
inline void CAlgorithm::GroupCabinets(std::vector<CabinetInfo>& vecCabinets) {

	const double angTol   = 1.0e-6;   // 方向比较的角度容差（弧度）
	const double maxDist  = 300.0;    // 同向柜体沿 FrontPlnDir 相邻投影的最大间距，超过即不同组
	const double boxTol   = 10.0;     // 侧夹门与组内柜体包围盒的交叉容差
	const char*  skipTag  = "LT_XianTiao";
	const char*  doorTag  = "LT_ZhuangSJ_CeJiaMen";

	// 阶段一：区分"不参与分组""侧夹门""参与方向分组"三类柜体
	std::vector<size_t> candidates;   // 参与方向分组
	std::vector<size_t> sideDoors;    // 侧夹门，阶段二按包围盒交叉补入
	candidates.reserve(vecCabinets.size());
	sideDoors.reserve(vecCabinets.size());
	for (size_t i = 0; i < vecCabinets.size(); ++i)
	{
		CabinetInfo& info = vecCabinets[i];
		info.groupID = 0;
		if (info.label.find(skipTag) != std::string::npos)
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
}
