#pragma once

// ============================================================================
// Viewer.h —— OCCT 可视化模块（渲染显示）
// COCCTViewer 封装 OCCT 可视化三要素：
//   - V3d_Viewer / V3d_View（视图与相机）
//   - AIS_InteractiveContext（交互对象上下文，负责模型显示）
//   - WNT_Window + Win32 窗口（渲染目标，控制台程序下直接弹窗查看）
// 用法：
//   COCCTViewer viewer;
//   if (viewer.Create(1280, 800, "OCCT 视图"))
//   {
//       viewer.DisplayShape(shape, Quantity_Color(Quantity_NOC_STEELBLUE));
//       viewer.FitAll();
//       viewer.Run();   // 进入消息循环，关闭窗口后返回
//   }
// 交互：左键单击选中 / 左键双击把该板子所属 Cabinet 合并为一个整体选中 / 左键拖动旋转 /
//       右键或中键平移 / 滚轮缩放
//       F 全图适配，R 重置视角，S 着色，W 线框，1/2/3/4 标准视图，Esc 退出
// ImGui：右侧固定属性页，选中对象后高亮并实时刷新属性内容；
//       双击进入 Cabinet 层级时属性页显示柜体信息与当前板子列表
// ============================================================================

#include <Windows.h>

#include <AIS_DisplayMode.hxx>
#include <AIS_InteractiveContext.hxx>
#include <AIS_InteractiveObject.hxx>
#include <AIS_Shape.hxx>
#include <AIS_TextLabel.hxx>
#include <TCollection_AsciiString.hxx>
#include <TCollection_ExtendedString.hxx>
#include <gp_Pnt.hxx>
#include <Aspect_DisplayConnection.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <Quantity_Color.hxx>
#include <TopoDS_Shape.hxx>
#include <V3d_TypeOfOrientation.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>
#include <WNT_Window.hxx>

#include <map>
#include <string>
#include <vector>

#include "Tests.h"      // JsonFrontPlaneInfo（JSON ParamTable 前置平面信息）

// 文件导入结果：成功 / 内容格式错误 / 未知文件类型
enum class ImportResult
{
    Success,
    FormatError,
    UnknownType
};

// 按扩展名导入几何文件：txt/json 按 JSON 格式解析建模（参考 JsonCabinetTest）。
// 成功时 shapes/names 非空且一一对应；失败时两者清空。
// outSpineWires 可选：非空时回传各 Sweep 节点的脊线 wire（路径曲线），供视图红色置顶显示。
// outFrontPlanes 可选：非空时回传各对象的 ParamTable 前置平面信息（与 shapes 一一对应）。
// outCabinets 可选：非空时回传各 Cabinet 的摘要信息（label / 名称 / 前置平面 / 标注位置）。
// outSectionProfiles 可选：非空时回传各对象的 Section 截面轮廓数据（与 shapes 一一对应；
// Sweep 为文件原始 Section，不含 XOFFSET/YOFFSET 平移），供属性页直接绘制轮廓。
// outStructureErrors 可选：非空时回传 Cabinet 结构错误（Name + 原因），供状态栏提示。
ImportResult ImportGeometryFile(const char* path,
                                std::vector<TopoDS_Shape>& shapes,
                                std::vector<std::string>& names,
                                std::vector<TopoDS_Shape>* outSpineWires = NULL,
                                std::vector<JsonFrontPlaneInfo>* outFrontPlanes = NULL,
                                std::vector<CabinetInfo>* outCabinets = NULL,
                                std::vector<SectionProfileData>* outSectionProfiles = NULL,
                                std::vector<CabinetStructureError>* outStructureErrors = NULL);

class COCCTViewer
{
public:
    COCCTViewer();
    ~COCCTViewer();

    // 创建窗口并初始化 OCCT 查看器（驱动 / 查看器 / 视图 / 上下文）
    bool Create(int width = 1280, int height = 800, const char* title = "OCCT Viewer");

    // 显示模型（AIS_Shape），可指定颜色与显示模式（默认着色）；name 用于属性页显示
    void DisplayShape(const TopoDS_Shape& shape);
    void DisplayShape(const TopoDS_Shape& shape, const Quantity_Color& color,
                      AIS_DisplayMode mode = AIS_Shaded, const char* name = NULL);
    void DisplayShapes(const std::vector<TopoDS_Shape>& shapes);
    // 线框显示且不做遮挡：对象置于 Topmost 图层（独立深度缓冲、最后绘制），
    // 视图中不做 HLR 消隐/遮挡判定，脊线等参考曲线始终完整可见
    void DisplayShapeOnTop(const TopoDS_Shape& shape, const Quantity_Color& color,
                           AIS_DisplayMode mode = AIS_WireFrame, const char* name = NULL);
    // 透明实体 + 虚线边框：面全透明不可见，仅以虚线绘制面边界；拾取只响应棱边（边框），透明面不响应
    void DisplayShapeDashed(const TopoDS_Shape& shape, const Quantity_Color& color,
                            double transparency = 1.0, double lineWidth = 2.0,
                            const char* name = NULL);
    // 显示 3D 文字标注（AIS_TextLabel：屏幕朝向、固定像素高度），返回标注对象句柄
    Handle(AIS_TextLabel) DisplayText(const gp_Pnt& position,
                                      const TCollection_AsciiString& text,
                                      const Quantity_Color& color, double height = 22.0,
                                      const char* name = NULL);
    // 同上，文本按 Unicode 传入（柜体名称等中文内容）
    Handle(AIS_TextLabel) DisplayText(const gp_Pnt& position,
                                      const TCollection_ExtendedString& text,
                                      const Quantity_Color& color, double height = 22.0,
                                      const char* name = NULL);

    // 显示默认地面网格：位于原点、法向 +Z（向上）的超大平面（代表地面），
    // 网格密度固定为 density 格（默认 100），网格线以灰色虚线绘制；
    // 网格仅作视觉参考，不参与拾取，也不参与 FitAll 适配
    void DisplayGroundGrid(double size = 200000.0, int density = 100);

    // 记录"最近一次显示的对象"的 JSON 参数表前置平面信息（ParamTable.FrontPlnDir /
    // ParamTable.FrontPlnPt），属性页据此显示对应条目。需紧跟对应的 DisplayShape 调用。
    void SetLastShapeFrontPlane(bool hasDir, const gp_Dir& dir, bool hasPt, const gp_Pnt& pt);

    // 记录"最近一次显示的对象"的 JSON Section 截面轮廓数据（文件原始数据，不含
    // XOFFSET/YOFFSET 平移），属性页"截面轮廓"直接按该数据绘制 2D 预览。
    // 需紧跟对应的 DisplayShape 调用。
    void SetLastShapeSectionProfile(const SectionProfileData& profile);

    // 记录"最近一次显示的对象"在导入结果 shapes 中的下标，供双击时按
    // CabinetInfo::shapeBegin/shapeEnd 反查该板子所属 Cabinet。
    // 需紧跟对应的 DisplayShape 调用；不设置的对象（脊线、标注等）不参与双击上溯。
    void SetLastShapeSourceIndex(size_t index);

    void RemoveAll();                                   // 清空已显示对象
    void FitAll();                                      // 全图适配并刷新
    void Redraw();                                      // 刷新视图
    void SetDisplayModeAll(AIS_DisplayMode mode);       // 切换全部对象显示模式
    void SetOrientation(V3d_TypeOfOrientation orient);  // 设置标准视图方向

    // 设置"图纸 -> 轴测图"导出使用的模型集合（不入视图，仅供菜单导出）
    void SetAxonometricShapes(const std::vector<TopoDS_Shape>& shapes);

    // 设置已导入的柜体信息（菜单"分组"基于这份数据计算，不再重新读取文件）
    void SetCabinets(const std::vector<CabinetInfo>& cabinets);

    // 进入模态消息循环，直到窗口关闭；返回后窗口与视图资源已释放
    int Run();

    bool IsCreated() const { return m_hWnd != NULL; }

    // OCCT 原生对象访问（需要更底层控制时使用）
    Handle(AIS_InteractiveContext) Context() const { return m_context; }
    Handle(V3d_View)               View()    const { return m_view; }
    Handle(V3d_Viewer)             Viewer()  const { return m_viewer; }

private:
    bool createWindow(int width, int height, const char* title);
    bool initOCCT();
    void destroy();

    void createMenu();                              // 创建窗口菜单栏（文件 -> 导入；图纸 -> 轴测图/立面图；分组）
    void onImport();                                // 打开对话框选择文件，按 JSON 导入并显示
    void onExportAxonometric();                     // 保存对话框 + 轴测图导出
    void onExportElevation();                       // 保存对话框 + 分组 + 立面图导出
    void onGroupCabinets();                         // 对已保存的柜体信息分组并显示组编号
    void clearGroupLabels();                        // 清除上一次分组显示的文字编号
    void onShowCabinetNumbers();                    // 在视图中显示各 Cabinet 的编号/名称
    void clearCabinetNumberLabels();                // 清除上一次显示的柜号文字

    // ---- ImGui 覆盖层（属性页） ----
    void initImGui();                               // 首次渲染时延迟初始化（需 GL 上下文就绪）
    void shutdownImGui();
    void renderFrame();                             // OCCT 渲染 + ImGui 绘制 + 交换缓冲
    void drawPropertyPanel();                       // 右侧固定属性页
    void drawCabinetPanel(int cabIndex);            // 属性页 Cabinet 层级内容（双击上溯后）
    void drawStatusBar();                           // 底部固定状态栏 + 结构错误弹窗
    void pick(int x, int y);                        // 左键单击拾取（替换当前选择）
    void pickCabinet(int x, int y);                 // 左键双击拾取：把所属 Cabinet 合并为一个整体选中
    void showCabinetCompound(int cabIndex);         // 生成并显示 Cabinet 合并体（隐藏原板子）
    void clearCabinetCompound();                    // 移除合并体并恢复原板子显示
    int  cabinetIndexForObject(const Handle(AIS_InteractiveObject)& obj) const; // 对象所属 Cabinet 下标
    void captureSelectionSnapshot();                // 记录左键按下前的选择（双击无归属时恢复）
    void restoreSelectionSnapshot();                // 恢复左键按下前的选择
    bool imguiWantsMouse() const;                   // ImGui 是否占用鼠标
    bool imguiWantsKeyboard() const;                // ImGui 是否占用键盘
    const char* objectName(const Handle(AIS_InteractiveObject)& obj) const;
    Handle(AIS_InteractiveObject) currentSelected() const;

    static LRESULT CALLBACK wndProcThunk(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);
    LRESULT onMessage(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

    void onLButtonDown(int x, int y);
    void onLButtonUp(int x, int y);
    void onLButtonDblClk(int x, int y);
    void onMouseMove(int x, int y, WPARAM keys);
    void onMouseWheel(short delta);
    void onKeyDown(WPARAM key);
    void onSize();

private:
    // 属性页附加信息：JSON 参数表中的前置平面（法向 + 平面上一点）
    struct FrontPlaneInfo
    {
        bool   hasDir = false;
        gp_Dir dir;
        bool   hasPt = false;
        gp_Pnt pt;
    };

    HWND m_hWnd;                                 // Win32 窗口句柄
    HMENU m_hMenu;                               // 窗口菜单栏

    Handle(Aspect_DisplayConnection) m_display;  // 显示连接（Windows 下为空句柄即可）
    Handle(OpenGl_GraphicDriver)     m_driver;   // OpenGL 图形驱动
    Handle(V3d_Viewer)               m_viewer;   // OCCT 查看器
    Handle(V3d_View)                 m_view;     // 视图（相机）
    Handle(AIS_InteractiveContext)   m_context;  // 交互上下文
    Handle(WNT_Window)               m_ntWindow; // 渲染目标窗口封装

    std::vector<Handle(AIS_Shape)>   m_displayed;// 已显示的模型对象
    Handle(AIS_Shape)                m_groundGrid; // 默认地面网格（灰色虚线，不参与拾取/适配）
    std::map<const AIS_InteractiveObject*, std::string> m_names; // 对象名称（属性页显示）
    std::map<const AIS_InteractiveObject*, FrontPlaneInfo> m_frontPlanes; // 对象前置平面（属性页显示）
    std::map<const AIS_InteractiveObject*, SectionProfileData> m_sectionProfiles; // 对象 Section 截面轮廓（属性页显示）
    std::map<const AIS_InteractiveObject*, size_t> m_shapeIndices; // 对象 -> 导入结果 shapes 下标（双击反查 Cabinet）
    std::vector<TopoDS_Shape>        m_axonometricShapes; // 轴测图导出模型
    std::vector<CabinetInfo>         m_cabinets;          // 已导入的柜体信息（分组数据来源）
    std::vector<CabinetStructureError> m_structureErrors; // 最近一次导入的 Cabinet 结构错误
    size_t                           m_importedObjectCount; // 最近一次成功导入的对象数（状态栏显示）
    bool                             m_hasImported;       // 是否已执行过至少一次成功导入
    std::vector<Handle(AIS_TextLabel)> m_groupLabels;     // 分组编号文字（重新分组时先清除）
    std::vector<Handle(AIS_TextLabel)> m_cabinetNumberLabels; // 柜号文字（与分组编号相互独立）
    Handle(AIS_Shape)                m_cabinetCompound;   // 双击上溯后显示的 Cabinet 合并体（无则为空）
    std::vector<Handle(AIS_Shape)>   m_cabinetHiddenShapes; // 合并体显示期间被隐藏的原板子

    bool m_imguiReady;                           // ImGui 是否已初始化
    bool m_lDown;                                // 左键按下（旋转 / 单击选中）
    bool m_dblClick;                             // 本次左键按下来自双击消息（松开时整柜选择）
    int  m_activeCabinet;                        // 属性页当前显示 Cabinet 层级的下标（-1 = 单板层级）
    std::vector<Handle(AIS_InteractiveObject)> m_selectionSnapshot; // 左键按下前的选择
    int  m_cabinetSnapshot;                      // 左键按下前的 Cabinet 层级下标
    bool m_rDown;                                // 右键按下（平移）
    bool m_mDown;                                // 中键按下（平移）
    bool m_dragging;                             // 左键按下后是否发生拖动（拖动则不触发选中）
    int  m_downX;                                // 左键按下时的位置（判断点击/拖动）
    int  m_downY;
    int  m_lastX;                                // 上一次鼠标位置
    int  m_lastY;
};
