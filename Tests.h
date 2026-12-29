#pragma once

// ============================================================================
// Tests.h —— 测试函数入口声明 + 测试用自定义数据结构
// 全部测试函数实现统一收集在 Tests.cpp；main.cpp 仅包含本头文件并逐个调用。
// 测试中使用的自定义数据结构（结构体 / 枚举 / 辅助类）统一在本头文件中定义。
// ============================================================================

#include <TopoDS_Shape.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Dir.hxx>
#include <iostream>
#include <streambuf>
#include <string>
#include <vector>

#include "dl_creationadapter.h"

// 视图文字标注（3D 锚点 + 文本内容），由 main.cpp 通过 COCCTViewer 显示
struct TextViewLabel
{
    gp_Pnt position;   // 标注锚点（模型坐标）
    std::string text;  // 标注文字（如编号 "1"）
};

// ---------- 扫掠轨迹 / 截面轮廓数据 ----------

// 扫掠轨迹段：直线（起终点）或圆弧（圆心/半径/法向轴 + 端点）
struct SweepPathSeg
{
    bool isArc;
    gp_Pnt start;
    gp_Pnt end;
    // 圆弧专属参数：圆心、半径、平面法向（start->end 沿该轴逆时针）
    gp_Pnt arcCenter;
    double arcRadius;
    gp_Dir arcAxis;
};

// U型扫掠轨迹数据：顺序相连的线段/圆弧集合
struct SweepPathData
{
    std::vector<SweepPathSeg> segments;
};

// 截面轮廓段（在截面平面局部 UV 坐标中定义）：
// 直线（两端点 + 长度校验值）或圆弧（局部圆心/半径/起止角，相对 U 轴）
struct SectionSeg
{
    bool isArc;
    // 直线段
    gp_Pnt2d lineStart;
    gp_Pnt2d lineEnd;
    double lineLength;          // 直线段长度（一致性校验用）
    // 圆弧段
    gp_Pnt2d arcCenter;
    double arcRadius;
    double startAngle;          // 弧度（标准数学角，相对 U 轴）
    double endAngle;            // 弧度
    bool isClockwise = false;   // 圆弧方向：false=逆时针 startAngle->endAngle，true=顺时针
    // 椭圆段（isEllipse=true 时生效，作为曲线段的一种：isArc 亦为 true）
    // arcCenter=中心，startAngle/endAngle=参数角（弧度，相对长轴方向），
    // isClockwise=轮廓走向；DXF ELLIPSE 参数角恒为逆时针，输出时顺时针段交换起止参数
    bool isEllipse = false;
    double majorRadius = 0.0;    // 长半轴
    double minorRatio = 1.0;     // 短轴/长轴 比
    double majorAxisAngle = 0.0; // 长轴方向角（弧度，相对 U 轴，逆时针）
};

// 带圆弧的截面轮廓数据：平面方位 + 局部轮廓段集合
struct SectionProfileData
{
    gp_Pnt planeOrigin;         // 局部 UV 原点（3D）
    gp_Dir planeNormal;         // 截面平面法向
    gp_Dir planeXRef;           // 局部 U 轴方向（须与法向不平行，V = 法向 x U）
    std::vector<SectionSeg> segments;
};

// ---------- JSON 线框数据 ----------

// JSON 单条扫掠定义
struct JsonSweepItem
{
    std::vector<gp_Pnt2d> sectionPts; // 截面多段线顶点（截面局部 UV 坐标，首末点重合=闭合）
    gp_Dir sectionNormal;             // 截面定义平面法向（截面局部 +Z，记录备查）
    gp_Pnt sweepStart;                // 扫掠路径起点（兼作截面放置锚点）
    gp_Pnt sweepEnd;                  // 扫掠路径终点
    gp_Dir sweepPlaneNormal;          // 扫掠平面法向（决定截面姿态，见 BuildSolidFromJsonItem）
    double startAng;                  // 起点切角角度（度），0=垂直端面不处理
    double endAng;                    // 终点切角角度（度），0=垂直端面不处理
};

// JSON 棱柱定义：闭合轮廓折线 + 拉伸方向 + 拉伸厚度
// 数据来源：test4.txt 中 {"Prism":{"Outline":[{PlaneNormal},{Segment}...],"Thickness":..}}
// PlaneNormal 仅作"方向"使用，已归一化为 gp_Dir；Thickness 为数值型拉伸长度。
struct JsonPrismItem
{
    std::vector<gp_Pnt> outlinePts; // 轮廓顶点（首末点重合=闭合）
    gp_Dir planeNormal;             // 拉伸方向（已归一化）
    double thickness;               // 拉伸厚度
};

// JSON 地面线定义（test6.txt 中 Ground 条目）
// 数据来源：{"Ground":[{"Line":{"start":{x,y,z},"end":{x,y,z}}}, ...]}
// Ground 是一个由若干独立线段组成的数组（不是有序多段线），每段自带起终点，
// 坐标为小写 x/y/z 的 3D 点（当前数据 Z 恒为 0，即位于世界 Z=0 平面）。
struct JsonGroundItem
{
    std::vector<std::pair<gp_Pnt, gp_Pnt> > lines; // 线段（起点, 终点）
};

// JSON 面轮廓线定义（test6.txt 中 FaceInfo 条目）
// 数据来源：{"FaceInfo":[{"start":{x,y,z},"end":{x,y,z}}, ...]}
// 与 Ground 类似是独立线段数组，区别是不套 "Line" 包装，start/end 直接为元素成员；
// 当前数据为竖直矩形面的四条边（Z 从 0 到 2800）。
struct JsonFaceInfoItem
{
    std::vector<std::pair<gp_Pnt, gp_Pnt> > lines; // 线段（起点, 终点）
};

// JSON 线框条目标签：标识该条目是棱柱、扫掠、包围盒、地面线、面轮廓线还是其他类型
enum class JsonWireKind
{
    Prism,
    Sweep,
    Box,      // 包围盒：3 个正交方向向量 + 3 向尺寸 + 最小角点
    Ground,   // 地面线：独立线段数组（元素套 Line）
    FaceInfo, // 面轮廓线：独立线段数组（元素直接含 start/end）
    Other
};

// JSON 包围盒定义（test4.txt 中 BoxDirX/Y/Z + BoxSize + MinimumPoint 顶层对象）
// 数据来源：{"BoxDirX":{X,Y,Z},"BoxDirY":{..},"BoxDirZ":{..},
//            "BoxSize":{X,Y,Z},"MinimumPoint":{X,Y,Z}}
// 三个方向向量需彼此正交（实际数据含 ~1e-16 数值噪声，按 1e-6 容忍判定）；
// BoxSize 三个分量必须 > 0；MinimumPoint 为包围盒"最小角"（local frame 原点）。
struct JsonBoxItem
{
    gp_Dir boxDirX;       // X 轴方向（已归一化）
    gp_Dir boxDirY;       // Y 轴方向（已归一化）
    gp_Dir boxDirZ;       // Z 轴方向（已归一化）
    double sizeX, sizeY, sizeZ;  // 三向尺寸（>0）
    gp_Pnt minimumPoint;  // 包围盒最小角点（local 原点）
    // 解析时记录的正交性诊断（dotX_Y, dotX_Z, dotY_Z；理论上=0，实际含噪声）
    double dotXY, dotXZ, dotYZ;
    bool orthoWarn;       // 正交性偏差超 1e-6 时为 true（仍可建模，仅告警）

    // 可选平面信息（Box.PlaneInfo）：PlaneDir 为平面法向，PlanePos 为平面上一点。
    // 有该信息时，JsonBoxTest 会在对应面上绘制红色交叉线。
    bool   hasPlane;
    gp_Dir planeDir;
    gp_Pnt planePos;
    int    groupID; //组ID
};

// JSON 节点参数表中的前置平面信息（ParamTable.FrontPlnDir / ParamTable.FrontPlnPt）
// 数据来源：{"ParamTable":{"FrontPlnDir":{x,y,z},"FrontPlnPt":{x,y,z}, ...}}
// FrontPlnDir 为前置平面法向，FrontPlnPt 为前置平面上的一点；
// 两个字段各自独立解析，缺失或非法时仅对应 has 标记为 false。
struct JsonFrontPlaneInfo
{
    bool   hasDir = false;  // 是否解析到 FrontPlnDir
    gp_Dir dir;             // 前置平面法向（已归一化）
    bool   hasPt = false;   // 是否解析到 FrontPlnPt
    gp_Pnt pt;              // 前置平面上一点
};

// ---------- 柜体（Cabinet）信息 ----------

// Cabinet 的摘要信息：JSON 导入阶段一次性保存（名称 / 前置平面 / 编号标注位置），
// 菜单"分组"只对这里已保存的数据做计算，不会在点击时重新加载 txt/json 文件。
struct CabinetInfo
{
    std::string label;                 // ParamTable.Label（含 "LT_XianTiao" / "LT_TaiMianZuHe" 的柜体不参与分组）
    std::string name;                  // ParamTable.Name
    std::string cabinetNumber;         // ParamTable.CabinetNumber（柜体编号，按文件原样保存；数据无该字段时为空）
    bool   hasFrontDir = false;        // 是否解析到 FrontPlnDir
    gp_Dir frontDir;                   // 前置平面法向（按文件 FrontPlnDir 原样保存，导入不做改写；
                                       // 分组依据：方向相同才可能同组）
    bool   hasFrontPt = false;         // 是否解析到 FrontPlnPt
    gp_Pnt frontPt;                    // 前置平面上一点（沿 frontDir 的间距决定是否同组）
    bool   hasLabelPos = false;        // 编号文字位置是否有效
    gp_Pnt labelPos;                   // 编号文字显示位置（柜体几何包围盒中心）
    bool   hasBox = false;             // 柜体几何包围盒是否有效
    gp_Pnt boxMin;                     // 包围盒最小角点（供侧夹门交叉判定）
    gp_Pnt boxMax;                     // 包围盒最大角点
    int    groupID = 0;                // 分组编号：0=未分组，1=A，2=B …（线条恒为 0，不参与编号）
    bool   isLine = false;             // 是否按线条方式处理（Label 含 "LT_XianTiao" 或 "LT_TaiMianZuHe"）
    std::vector<int> lineGroupIDs;     // 线条/台面组合所属分组编号（可同时属于多个组，升序）；其他为空
    // 台面轮廓（Prism.Outline）/ 脚线轨迹（Sweep 路径）的 3D 段：导入阶段按 JSON 原样提取，
    // 分组时用它与组总 box 判交（线条 / 台面组合专用，其他 Cabinet 为空）
    std::vector<SweepPathSeg> traceSegs;
    size_t shapeBegin = 0;             // 本柜体几何在导入结果 shapes 中的起始下标
    size_t shapeEnd = 0;               // 本柜体几何在导入结果 shapes 中的结束下标（不含）
};

// Cabinet 结构错误：导入阶段发现 Cabinet/Children 层级不符合约定时收集，
// name 为该 Cabinet 的 ParamTable.Name（缺失时按位置兜底），reason 为具体原因。
struct CabinetStructureError
{
    std::string name;      // Cabinet 名称（ParamTable.Name，缺失时为 "Cabinet #序号"）
    std::string reason;    // 结构错误原因（含 Children/节点路径，便于定位）
};

// JSON 线框条目统一容器
struct JsonWireItem
{
    JsonWireKind kind;
    JsonPrismItem  prism;   // kind==Prism 时有效
    JsonSweepItem  sweep;   // kind==Sweep 时有效
    JsonBoxItem    box;      // kind==Box 时有效
    JsonGroundItem ground;   // kind==Ground 时有效
    JsonFaceInfoItem face;   // kind==FaceInfo 时有效
    std::string kindName;    // 调试用：原始类型名
};

// ---------- 测试辅助类 ----------

// dxflib 测试用的读取回调：统计读到的 LINE 实体
class DXFReadCounter : public DL_CreationAdapter {
public:
    int lineCount = 0;

    void addLine(const DL_LineData& data) override {
        std::cout << "  读到线段: (" << data.x1 << ", " << data.y1 << ", " << data.z1
                  << ") -> (" << data.x2 << ", " << data.y2 << ", " << data.z2 << ")" << std::endl;
        lineCount++;
    }
};

// PerThreadBuf：将 std::cout 重定向到 thread_local 缓冲区，实现多线程下逐线程独立缓冲输出
// 用法：安装到 cout 后，每个线程通过 TakeString() 取走自己线程累积的输出并清空
class PerThreadBuf : public std::streambuf
{
public:
    // 取走当前线程累积的输出并清空缓冲
    std::string TakeString()
    {
        std::string out;
        out.swap(tls_buf);
        return out;
    }
    // 清空当前线程缓冲
    void Clear() { tls_buf.clear(); }
protected:
    std::streamsize xsputn(const char* s, std::streamsize n) override
    {
        tls_buf.append(s, static_cast<size_t>(n));
        return n;
    }
    int_type overflow(int_type c) override
    {
        if (!traits_type::eq_int_type(c, traits_type::eof()))
            tls_buf.push_back(traits_type::to_char_type(c));
        return !traits_type::eof();
    }
private:
    thread_local static std::string tls_buf;   // 每线程独立缓冲
};

// ---------- 测试函数入口 ----------

int OCCT_Test();
int BuildHollowPrismTest();
int BuildFaceOnInclinedPlaneTest();
int LineSweepDXFTest();
int UnorderedPathSweepDXFTest();
// outSpineWires 可选：非空时回传每条扫掠定义的脊线（原始 3D 直线，起点->终点），
// 供视图以红色线框叠加显示；脊线不做 HLR 消隐/遮挡计算，整条路径始终可见。
int JsonWireSweepTest(const char* file, TopoDS_Shape& resultModel,
                      std::vector<TopoDS_Shape>* outSpineWires = NULL);
int JsonWireTest2(const char* file, TopoDS_Shape& resultModel);
int JsonBoxTest(const char* file, std::vector<TopoDS_Shape>& boxShapes,
                std::vector<TopoDS_Shape>& crossShapes,
                std::vector<TextViewLabel>& numberLabels,
                std::vector<TopoDS_Shape>& groupBoxes,
                std::vector<TopoDS_Shape>& groundLines,
                std::vector<TopoDS_Shape>& faceLines);

// 新 test6.txt（Cabinent/Children 多层 JSON）解析与建模。
// 顶层支持数组，或带 "Cabinets" 数组的对象（test10.txt 新结构：{"Cabinets":[条目...]}），
// Cabinets 下的条目与数组顶层条目同构，展开后只遍历一次，不会重复导入同一批对象。
// 递归遍历每个 Cabinent 下所有 Children 组内的节点：Prism/Box/Sweep 各生成一个实体，
// Component/Polymorphism 仅作为容器继续下钻；Ground/FaceInfo 按顶层条目各生成一组 3D 线段。
// 所有结果依次追加到 shapes，对象名并行追加到 names（取 ParamTable.Name，缺失时按类型兜底）。
// outSpineWires 可选：非空时回传各 Sweep 节点的脊线 wire（路径曲线），供视图红色置顶显示。
// outFrontPlanes 可选：非空时回传各对象的 ParamTable 前置平面信息（与 shapes 一一对应），
// 供属性页显示 FrontPlnDir / FrontPlnPt。
// outCabinets 可选：非空时回传各 Cabinet 的摘要信息（label / 名称 / 前置平面 / 标注位置），
// 供"分组"算法与编号显示使用；导入后不再需要重新解析文件。
// outSectionProfiles 可选：非空时回传各对象的 Section 截面轮廓数据（与 shapes 一一对应），
// Sweep 对象为文件中的原始 Section（不含 XOFFSET/YOFFSET 平移），其余对象 segments 为空；
// 供属性页"截面轮廓"直接按文件数据绘制，不再从扫掠壳端盖面提取。
// outStructureErrors 可选：非空时回传 Cabinet 结构错误列表（Name + 原因）。结构问题不阻断
// 导入，正常节点照常建模；这些错误供导入对话框状态栏提示。
int JsonCabinetTest(const char* file, std::vector<TopoDS_Shape>& shapes,
                    std::vector<std::string>& names,
                    std::vector<TopoDS_Shape>* outSpineWires = NULL,
                    std::vector<JsonFrontPlaneInfo>* outFrontPlanes = NULL,
                    std::vector<CabinetInfo>* outCabinets = NULL,
                    std::vector<SectionProfileData>* outSectionProfiles = NULL,
                    std::vector<CabinetStructureError>* outStructureErrors = NULL);
int ShapeClassTest();
int CombineBoxTest();
int ExpandBoxTest();

// test6.txt 轴测图 PDF 测试（libharu）：读取 Cabinet 多层 JSON 并建模，做等轴测 HLR 消隐投影，
// 将可见边折线按比例缩放写入 A3 横向 PDF。
// outShapes/outNames 可选：非空时回传建模结果（含名称），供主程序视图显示复用，避免重复建模。
int CabinetAxonometricPdfTest(const char* file, const char* pdfFile,
                              std::vector<TopoDS_Shape>* outShapes = NULL,
                              std::vector<std::string>* outNames = NULL);

// 轴测图通用导出：对给定形状做等轴测 HLR 消隐投影（与 CabinetAxonometricPdfTest
// 相同的视线/上方向与投影流程），再按输出文件扩展名写入：
//   .pdf -> libharu（A3 横向、自动缩放居中）
//   .dxf -> dxflib（投影坐标直接写入，一个可见边一条 POLYLINE）
// 成功返回 0，失败返回 -1。title 仅用于 PDF 标题（可为 NULL）。
int ExportAxonometricDrawing(const std::vector<TopoDS_Shape>& shapes,
                             const char* outFile,
                             const char* title = NULL);

// 立面图通用导出：按 cabinets 中已写入的 groupID 逐组生成正视图。
//   - 观察方向：组正方向 = 组内柜体的 FrontPlnDir（按文件内容原样使用，导入不改写），
//     由组内参与方向判定的柜体投票取多数；相机位于该方向一侧（projDir = +正方向），
//     屏幕上方向取世界 +Z（视线平行 Z 轴时回退世界 +X）。
//   - 投影范围：仅该组柜体自身的几何（shapeBegin/shapeEnd 区间），HLR 消隐，
//     输出范围即该组投影包围盒；Ground / FaceInfo / 未分组柜体不参与。
//   - 侧向柜体：每组用组总 box 沿视图左右（up × projDir）各外扩 100、并沿 +projDir
//     （组正方向，朝观察者）再外扩 100，收集方向与本组不同且与其相交的柜体
//     （LT_XianTiao 线条、LT_TaiMianZuHe 台面组合与 LT_ZhuangShiJian 装饰件除外）；这些柜体只按自身 box 在视图中画
//     虚线矩形框 + 两条对角线，不参与遮挡计算，也不影响其在本组立面图中的显示。
//   - 线条 / 台面组合：按 CabinetInfo::lineGroupIDs 判定归属（同一对象可归属多个组，
//     每组各画一次；未归属或没有包围盒的跳过）。各自的世界轴对齐包围盒按本组视图方向
//     投影成 2D 矩形，画实线轮廓 + 45° 斜线填充（间距固定 100 模型单位），
//     线条放 <组>-LINE 图层、台面组合放 <组>-TOP 图层，填充与轮廓同图层。
//     它们只用 box 表达结构，不参与 HLR 遮挡计算，叠加绘制在柜体实线之上。
//   - 多张立面按组号（A、B、C …）从左到右排成一行，1:1 实物尺寸，底边对齐，
//     相邻立面间隔 100 模型单位；每张图正下方标注"A向立面图"等文字。
//   - .pdf：libharu，每组一页 A4 横向，每页按本组图幅独立等比缩放居中，
//     左上角标题、图下方组标题，左下角标注该页精确比例（如"比例 1:13.60"）；
//     .dxf：dxflib，全部立面写入同一文件，1:1 坐标，每组一个以组号命名的图层
//     （另加 <组>-SIDE 侧向柜体、<组>-LINE 线条、<组>-TOP 台面组合图层）。
// 成功返回 0，失败返回 -1。调用前需先执行分组（CAlgorithm::GroupCabinets）。
int ExportElevationDrawings(const std::vector<TopoDS_Shape>& shapes,
                            const std::vector<CabinetInfo>& cabinets,
                            const char* outFile);

//测试box解决重叠的问题
int TestBoxMoveAlgo(const char* file);
