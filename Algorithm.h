#pragma once
#include "Tests.h"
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
	void MoveY(const DOUBLE& dMove) {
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
};

//vecWriteItems 分组功能。按照JsonBoxItem中DirX的方向分组，同向分为一组，并设置组ID
//组ID从1开始编号；非 Box 条目不含 DirX，不参与分组
void CAlgorithm::GroupBoxByLDir(std::vector<JsonWireItem>& vecWriteItems) {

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

void CAlgorithm::MoveBoxNoCrossed(std::vector<TxtBoxInfo>& vecAllBoxes) {

	const DOUBLE gap = 10.0;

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
				const DOUBLE dMove = static_cast<DOUBLE>(vecAllBoxes[i].mMax.y())
					- static_cast<DOUBLE>(vecAllBoxes[j].mMin.y()) + gap;
				vecAllBoxes[i].MoveY(dMove);
				hasCrossed = true;
				break;
			}
		} while (hasCrossed);
	}
}