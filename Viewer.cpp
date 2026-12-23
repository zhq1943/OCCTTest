#include "Viewer.h"
#include "Tests.h"      // ExportAxonometricDrawing（轴测图导出）
#include "Algorithm.h"  // CAlgorithm::GroupCabinets（菜单"分组"）

#include <commdlg.h>    // GetSaveFileNameW（保存对话框）
#include <string.h>     // _wcsicmp / strstr
#include <math.h>       // fabs（截面轮廓平面判断）

// ============================================================================
// Viewer.cpp —— OCCT 可视化模块实现
// 基于 OCCT 的 OpenGl 驱动 + V3d 视图 + AIS 交互上下文，渲染目标为
// 本类自行创建的 Win32 窗口（WNT_Window 封装已有 HWND）。
// ============================================================================

#include <Aspect_GradientFillMethod.hxx>
#include <Aspect_TypeOfLine.hxx>
#include <Graphic3d_ZLayerId.hxx>
#include <Prs3d_LineAspect.hxx>
#include <Quantity_NameOfColor.hxx>
#include <Quantity_TypeOfColor.hxx>
#include <TCollection_ExtendedString.hxx>
#include <V3d_TypeOfOrientation.hxx>

// 选中 / 预高亮样式
#include <Prs3d_Drawer.hxx>
// 属性页所需：包围盒与拓扑统计
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRep_Builder.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <TopoDS_Compound.hxx>
#include <TopAbs.hxx>
#include <TopExp_Explorer.hxx>
// 属性页“截面轮廓”：从扫掠壳的平面端盖提取外环并离散为 2D 折线
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>
#include <OpenGl_Context.hxx>
#include <AIS_SelectionScheme.hxx>

// ImGui：平台后端 + OpenGL3 渲染后端（与 OCCT 共用同一个 GL 上下文）
#include "imgui.h"
#include "imgui_impl_win32.h"
#include "imgui_impl_opengl3.h"

// ImGui 平台后端的消息处理函数（官方头文件未直接声明，需按文档自行前置声明）
extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam);

#include <windowsx.h>   // GET_X_LPARAM / GET_Y_LPARAM

namespace
{
    const wchar_t* kWndClassName = L"OCCTViewerWindow";
    const UINT kCmdImport          = 40002;   // 菜单命令：文件 -> 导入
    const UINT kCmdExportAxonometric = 40001;   // 菜单命令：图纸 -> 轴测图
    const UINT kCmdGroupCabinets   = 40003;   // 菜单命令：分组 -> 柜体分组
}

// ----------------------------------------------------------------------------
COCCTViewer::COCCTViewer()
    : m_hWnd(NULL)
    , m_hMenu(NULL)
    , m_imguiReady(false)
    , m_lDown(false)
    , m_rDown(false)
    , m_mDown(false)
    , m_dragging(false)
    , m_downX(0)
    , m_downY(0)
    , m_lastX(0)
    , m_lastY(0)
{
}

// ----------------------------------------------------------------------------
COCCTViewer::~COCCTViewer()
{
    destroy();
}

// ----------------------------------------------------------------------------
// 创建窗口并初始化 OCCT 查看器
bool COCCTViewer::Create(int width, int height, const char* title)
{
    if (m_hWnd != NULL)
    {
        return true;    // 已创建
    }
    return createWindow(width, height, title) && initOCCT();
}

// ----------------------------------------------------------------------------
// 注册窗口类（仅一次）并创建 Win32 窗口
bool COCCTViewer::createWindow(int width, int height, const char* title)
{
    HINSTANCE hInst = GetModuleHandleW(NULL);

    static bool classRegistered = false;
    if (!classRegistered)
    {
        WNDCLASSEXW wc    = {};
        wc.cbSize         = sizeof(wc);
        wc.style          = CS_OWNDC | CS_HREDRAW | CS_VREDRAW; // OpenGL 必须 CS_OWNDC
        wc.lpfnWndProc    = &COCCTViewer::wndProcThunk;
        wc.hInstance      = hInst;
        wc.hCursor        = LoadCursorW(NULL, IDC_ARROW);
        wc.hbrBackground  = NULL;   // 背景由 OpenGL 绘制，避免闪烁
        wc.lpszClassName  = kWndClassName;
        if (RegisterClassExW(&wc) == 0)
        {
            return false;
        }
        classRegistered = true;
    }

    // 标题 char -> wchar_t（项目未启用 /utf-8，窄字面量按系统代码页 GBK 编码）
    wchar_t wTitle[256] = {};
    MultiByteToWideChar(CP_ACP, 0, title, -1, wTitle, 255);

    m_hWnd = CreateWindowExW(0, kWndClassName, wTitle,
                             WS_OVERLAPPEDWINDOW | WS_CLIPSIBLINGS | WS_CLIPCHILDREN,
                             CW_USEDEFAULT, CW_USEDEFAULT, width, height,
                             NULL, NULL, hInst, NULL);
    if (m_hWnd == NULL)
    {
        return false;
    }

    SetWindowLongPtrW(m_hWnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(this));
    createMenu();               // 菜单栏：文件 -> 导入；图纸 -> 轴测图
    ShowWindow(m_hWnd, SW_SHOW);
    UpdateWindow(m_hWnd);
    return true;
}

// ----------------------------------------------------------------------------
// 创建窗口菜单栏："文件"（其下"导入"）、"图纸"（其下"轴测图"）、"分组"（其下"柜体分组"）
void COCCTViewer::createMenu()
{
    HMENU hBar = CreateMenu();
    HMENU hFile = CreatePopupMenu();
    HMENU hDrawing = CreatePopupMenu();
    HMENU hGroup = CreatePopupMenu();
    if (hBar == NULL || hFile == NULL || hDrawing == NULL || hGroup == NULL)
    {
        if (hBar != NULL) DestroyMenu(hBar);
        if (hFile != NULL) DestroyMenu(hFile);
        if (hDrawing != NULL) DestroyMenu(hDrawing);
        if (hGroup != NULL) DestroyMenu(hGroup);
        return;
    }
    AppendMenuW(hFile, MF_STRING, kCmdImport, L"导入");
    AppendMenuW(hDrawing, MF_STRING, kCmdExportAxonometric, L"轴测图");
    AppendMenuW(hGroup, MF_STRING, kCmdGroupCabinets, L"柜体分组");
    AppendMenuW(hBar, MF_POPUP, reinterpret_cast<UINT_PTR>(hFile), L"文件");
    AppendMenuW(hBar, MF_POPUP, reinterpret_cast<UINT_PTR>(hDrawing), L"图纸");
    AppendMenuW(hBar, MF_POPUP, reinterpret_cast<UINT_PTR>(hGroup), L"分组");
    m_hMenu = hBar;
    SetMenu(m_hWnd, m_hMenu);
}

// ----------------------------------------------------------------------------
// 初始化 OCCT 可视化对象链：驱动 -> 查看器 -> 视图(+窗口) -> 交互上下文
bool COCCTViewer::initOCCT()
{
    m_driver = new OpenGl_GraphicDriver(m_display);     // Windows 下显示连接为空
    // 由本类负责交换前后缓冲：OCCT 只渲染到后缓冲，ImGui 覆盖层绘制完成后统一 SwapBuffers
    m_driver->SetBuffersNoSwap(Standard_True);

    m_viewer = new V3d_Viewer(m_driver);
    m_viewer->SetDefaultLights();                       // 默认灯光（头灯 + 环境光）
    m_viewer->SetLightOn();

    // Topmost 图层：关闭深度测试并在绘制前清空深度缓冲，
    // 置于该图层的对象（脊线等参考曲线）不做遮挡计算，始终完整可见
    {
        Graphic3d_ZLayerSettings topSettings = m_viewer->ZLayerSettings(Graphic3d_ZLayerId_Topmost);
        topSettings.SetEnableDepthTest(Standard_False);
        topSettings.SetClearDepth(Standard_True);
        m_viewer->SetZLayerSettings(Graphic3d_ZLayerId_Topmost, topSettings);
    }

    m_view = m_viewer->CreateView();

    m_ntWindow = new WNT_Window(reinterpret_cast<Aspect_Handle>(m_hWnd));
    m_view->SetWindow(m_ntWindow);
    if (!m_ntWindow->IsMapped())
    {
        m_ntWindow->Map();
    }

    // 深灰渐变背景
    m_view->SetBgGradientColors(Quantity_Color(0.28, 0.31, 0.38, Quantity_TOC_RGB),
                                Quantity_Color(0.10, 0.11, 0.14, Quantity_TOC_RGB),
                                Aspect_GradientFillMethod_Vertical,
                                Standard_False);

    m_context = new AIS_InteractiveContext(m_viewer);
    m_context->SetDisplayMode(AIS_Shaded, Standard_False);  // 默认着色模式

    // 选中高亮：金色；悬停预高亮：青色（均保持实体着色，突出显示）
    Handle(Prs3d_Drawer) selStyle = m_context->SelectionStyle();
    selStyle->SetColor(Quantity_Color(Quantity_NOC_GOLD));
    m_context->SetSelectionStyle(selStyle);
    Handle(Prs3d_Drawer) hovStyle = m_context->HighlightStyle();
    hovStyle->SetColor(Quantity_Color(Quantity_NOC_CYAN1));
    m_context->SetHighlightStyle(hovStyle);

    // 场景默认地面网格（原点、法向 +Z、固定 100 格、灰色虚线）
    DisplayGroundGrid();
    return true;
}

// ----------------------------------------------------------------------------
// 释放视图与窗口资源（先于 HWND 销毁调用，断开 OCCT 与 HWND 的关联）
void COCCTViewer::destroy()
{
    shutdownImGui();            // 需在 OCCT 视图/GL 上下文释放前销毁 ImGui 资源

    if (m_hMenu != NULL)
    {
        if (m_hWnd != NULL)
        {
            SetMenu(m_hWnd, NULL);
        }
        DestroyMenu(m_hMenu);
        m_hMenu = NULL;
    }

    if (!m_view.IsNull())
    {
        m_view->Remove();       // 视图与窗口解绑
    }
    m_displayed.clear();
    m_names.clear();
    m_frontPlanes.clear();
    m_context.Nullify();
    m_view.Nullify();
    m_viewer.Nullify();
    m_ntWindow.Nullify();
    m_driver.Nullify();
    m_display.Nullify();

    if (m_hWnd != NULL)
    {
        HWND hWnd = m_hWnd;
        m_hWnd = NULL;          // 先清空，WM_DESTROY 中不再重复处理
        DestroyWindow(hWnd);
    }
}

// ----------------------------------------------------------------------------
void COCCTViewer::DisplayShape(const TopoDS_Shape& shape)
{
    DisplayShape(shape, Quantity_Color(Quantity_NOC_STEELBLUE), AIS_Shaded);
}

// ----------------------------------------------------------------------------
void COCCTViewer::DisplayShape(const TopoDS_Shape& shape, const Quantity_Color& color,
                               AIS_DisplayMode mode, const char* name)
{
    if (shape.IsNull() || m_context.IsNull())
    {
        return;
    }

    Handle(AIS_Shape) aisShape = new AIS_Shape(shape);
    aisShape->SetColor(color);
    aisShape->SetDisplayMode(mode);
    aisShape->Attributes()->SetFaceBoundaryDraw(Standard_True); // 着色时描边，轮廓更清晰
    m_context->Display(aisShape, Standard_False);               // 延迟刷新，由 FitAll/Redraw 统一触发
    m_displayed.push_back(aisShape);

    char autoName[64] = {};
    if (name == NULL)
    {
        sprintf_s(autoName, u8"模型 #%d", static_cast<int>(m_displayed.size()));
        name = autoName;
    }
    m_names[aisShape.get()] = name;
}

// ----------------------------------------------------------------------------
// 透明实体 + 虚线边框：面设置为指定透明度（默认 1.0 即完全透明、不可见），
// 仅保留面边界并以虚线绘制，用于显示"总 box"的外框
void COCCTViewer::DisplayShapeDashed(const TopoDS_Shape& shape, const Quantity_Color& color,
                                     double transparency, double lineWidth, const char* name)
{
    if (shape.IsNull() || m_context.IsNull())
    {
        return;
    }

    Handle(AIS_Shape) aisShape = new AIS_Shape(shape);
    aisShape->SetColor(color);
    aisShape->SetDisplayMode(AIS_Shaded);
    aisShape->SetTransparency(transparency);
    aisShape->Attributes()->SetFaceBoundaryDraw(Standard_True);
    Handle(Prs3d_LineAspect) dashAspect = new Prs3d_LineAspect(color, Aspect_TOL_DASH, lineWidth);
    aisShape->Attributes()->SetFaceBoundaryAspect(dashAspect);  // 面边界改为虚线
    m_context->Display(aisShape, Standard_False);

    // 拾取只响应虚线边框（真实棱边）：先关掉默认的整形状选择模式（0，含面），
    // 再只激活棱边选择模式（2），透明面不参与命中检测。
    m_context->Deactivate(aisShape);
    m_context->Activate(aisShape, AIS_Shape::SelectionMode(TopAbs_EDGE));

    m_displayed.push_back(aisShape);

    char autoName[64] = {};
    if (name == NULL)
    {
        sprintf_s(autoName, u8"虚线框 #%d", static_cast<int>(m_displayed.size()));
        name = autoName;
    }
    m_names[aisShape.get()] = name;
}

// ----------------------------------------------------------------------------
// 线框显示且不做遮挡：对象放到 Topmost 图层（独立深度缓冲、最后绘制），
// 视图不计算遮挡、不做 HLR 消隐，位于实体内部的线段同样完整绘制
void COCCTViewer::DisplayShapeOnTop(const TopoDS_Shape& shape, const Quantity_Color& color,
                                    AIS_DisplayMode mode, const char* name)
{
    if (shape.IsNull() || m_context.IsNull())
    {
        return;
    }

    Handle(AIS_Shape) aisShape = new AIS_Shape(shape);
    aisShape->SetColor(color);
    aisShape->SetDisplayMode(mode);
    aisShape->SetZLayer(Graphic3d_ZLayerId_Topmost);   // 不做遮挡计算
    // 线宽加粗，保证脊线在实体表面之上清晰可辨
    aisShape->Attributes()->SetLineAspect(new Prs3d_LineAspect(color, Aspect_TOL_SOLID, 2.0));
    m_context->Display(aisShape, Standard_False);

    m_displayed.push_back(aisShape);

    char autoName[64] = {};
    if (name == NULL)
    {
        sprintf_s(autoName, u8"置顶线框 #%d", static_cast<int>(m_displayed.size()));
        name = autoName;
    }
    m_names[aisShape.get()] = name;
}

// ----------------------------------------------------------------------------
// 批量显示：自动从调色板取色区分不同模型
void COCCTViewer::DisplayShapes(const std::vector<TopoDS_Shape>& shapes)
{
    static const Quantity_NameOfColor palette[] =
    {
        Quantity_NOC_STEELBLUE,
        Quantity_NOC_INDIANRED3,
        Quantity_NOC_DARKOLIVEGREEN3,
        Quantity_NOC_GOLD,
        Quantity_NOC_MEDIUMORCHID3,
        Quantity_NOC_CYAN3,
    };
    for (size_t i = 0; i < shapes.size(); ++i)
    {
        DisplayShape(shapes[i], Quantity_Color(palette[i % 6]), AIS_Shaded);
    }
}

// ----------------------------------------------------------------------------
// 显示 3D 文字标注：AIS_TextLabel 以屏幕朝向渲染，锚点为模型坐标。
// 返回创建出的标注对象句柄（入参非法时返回空句柄），便于调用方后续移除。
Handle(AIS_TextLabel) COCCTViewer::DisplayText(const gp_Pnt& position,
                                               const TCollection_AsciiString& text,
                                               const Quantity_Color& color, double height,
                                               const char* name)
{
    if (text.IsEmpty() || m_context.IsNull())
    {
        return Handle(AIS_TextLabel)();
    }

    Handle(AIS_TextLabel) label = new AIS_TextLabel();
    label->SetText(TCollection_ExtendedString(text));
    label->SetPosition(position);
    label->SetColor(color);
    label->SetHeight(height);
    label->SetZoomable(Standard_False);   // 固定像素高度，不随缩放变化
    // 放到 Topmost 图层（独立深度缓冲），文字始终绘制在模型之上，不会被 box 遮挡
    label->SetZLayer(Graphic3d_ZLayerId_Topmost);
    m_context->Display(label, Standard_False);

    if (name != NULL)
    {
        m_names[label.get()] = name;
    }
    else
    {
        m_names[label.get()] = std::string(u8"标注 ") + text.ToCString();
    }
    return label;
}

// ----------------------------------------------------------------------------
// 默认地面网格：以原点为中心、法向 +Z（向上）的巨大平面，固定 density 格，
// 网格线灰色虚线绘制；仅作视觉参考，不参与拾取，也不参与 FitAll 适配
void COCCTViewer::DisplayGroundGrid(double size, int density)
{
    if (m_context.IsNull() || size <= 0.0 || density <= 0)
    {
        return;
    }

    // 已存在则先擦除，避免重复叠加
    if (!m_groundGrid.IsNull())
    {
        m_context->Remove(m_groundGrid, Standard_False);
        m_groundGrid.Nullify();
    }

    const double half = size * 0.5;                          // 网格半边长（超大范围）
    const double step = size / static_cast<double>(density); // 格距 = 总尺寸 / 网格密度

    // 逐条生成网格线（XOY 平面、z=0），组装为一个复合形状整体显示
    BRep_Builder builder;
    TopoDS_Compound grid;
    builder.MakeCompound(grid);
    for (int i = 0; i <= density; ++i)
    {
        const double t = -half + step * i;
        // 平行 Y 轴（x = t 固定）
        builder.Add(grid, BRepBuilderAPI_MakeEdge(gp_Pnt(t, -half, 0.0),
                                                 gp_Pnt(t, half, 0.0)).Edge());
        // 平行 X 轴（y = t 固定）
        builder.Add(grid, BRepBuilderAPI_MakeEdge(gp_Pnt(-half, t, 0.0),
                                                 gp_Pnt(half, t, 0.0)).Edge());
    }

    Handle(AIS_Shape) aisGrid = new AIS_Shape(grid);
    const Quantity_Color gridColor(Quantity_NOC_GRAY50);    // 灰色，与地面线一致
    aisGrid->SetColor(gridColor);
    aisGrid->SetDisplayMode(AIS_WireFrame);
    // 灰色虚线：线框（WireAspect）与边界线（LineAspect）同时设为虚线
    Handle(Prs3d_LineAspect) dashAspect = new Prs3d_LineAspect(gridColor, Aspect_TOL_DASH, 1.0);
    aisGrid->Attributes()->SetWireAspect(dashAspect);
    aisGrid->Attributes()->SetLineAspect(dashAspect);
    m_context->Display(aisGrid, Standard_False);

    // 仅作参考：不参与拾取，避免鼠标点选误中巨大网格
    m_context->Deactivate(aisGrid);
    m_groundGrid = aisGrid;
}

// ----------------------------------------------------------------------------
// 记录最近一次显示对象的 JSON 参数表前置平面信息，供属性页显示
void COCCTViewer::SetLastShapeFrontPlane(bool hasDir, const gp_Dir& dir,
                                         bool hasPt, const gp_Pnt& pt)
{
    if (m_displayed.empty() || m_displayed.back().IsNull())
    {
        return;
    }
    FrontPlaneInfo& info = m_frontPlanes[m_displayed.back().get()];
    info.hasDir = hasDir;
    info.dir    = dir;
    info.hasPt  = hasPt;
    info.pt     = pt;
}

// ----------------------------------------------------------------------------
void COCCTViewer::RemoveAll()
{
    if (m_context.IsNull())
    {
        return;
    }
    m_context->EraseAll(Standard_False);
    m_displayed.clear();
    m_names.clear();
    m_frontPlanes.clear();
    m_groupLabels.clear();      // EraseAll 已一并清除分组编号文字，这里只丢弃句柄
    // 地面网格不属于模型数据，清空后重新显示，保持场景始终有地面参考
    if (!m_groundGrid.IsNull())
    {
        m_context->Display(m_groundGrid, Standard_False);
    }
}

// ----------------------------------------------------------------------------
void COCCTViewer::FitAll()
{
    if (m_view.IsNull())
    {
        return;
    }
    // 仅按实际模型（m_displayed）计算包围盒：超大地面网格不参与适配，
    // 否则模型会被压缩成一个点
    Bnd_Box box;
    for (size_t i = 0; i < m_displayed.size(); ++i)
    {
        if (!m_displayed[i].IsNull() && !m_displayed[i]->Shape().IsNull())
        {
            BRepBndLib::Add(m_displayed[i]->Shape(), box);
        }
    }
    if (!box.IsVoid())
    {
        m_view->FitAll(box, 0.01);
    }
    else
    {
        m_view->FitAll();
    }
    m_view->Redraw();
}

// ----------------------------------------------------------------------------
void COCCTViewer::Redraw()
{
    if (!m_view.IsNull())
    {
        m_view->Redraw();
    }
}

// ----------------------------------------------------------------------------
// 切换全部已显示对象的显示模式（着色 / 线框）
void COCCTViewer::SetDisplayModeAll(AIS_DisplayMode mode)
{
    if (m_context.IsNull())
    {
        return;
    }
    for (std::vector<Handle(AIS_Shape)>::iterator it = m_displayed.begin(); it != m_displayed.end(); ++it)
    {
        m_context->SetDisplayMode(*it, mode, Standard_False);
    }
    m_context->UpdateCurrentViewer();
}

// ----------------------------------------------------------------------------
void COCCTViewer::SetOrientation(V3d_TypeOfOrientation orient)
{
    if (m_view.IsNull())
    {
        return;
    }
    m_view->SetProj(orient);
    FitAll();
}

// ----------------------------------------------------------------------------
void COCCTViewer::SetAxonometricShapes(const std::vector<TopoDS_Shape>& shapes)
{
    m_axonometricShapes = shapes;
}

// ----------------------------------------------------------------------------
// 记录已导入的柜体信息：菜单"分组"只基于这份数据计算，不再重新读取文件
void COCCTViewer::SetCabinets(const std::vector<CabinetInfo>& cabinets)
{
    m_cabinets = cabinets;
}

// ----------------------------------------------------------------------------
// 按扩展名导入几何文件：仅 txt/json 按 JSON 格式尝试建模（参考 JsonCabinetTest）。
// 格式错误（解析失败/未生成任何对象）与未知类型分别返回对应状态。
ImportResult ImportGeometryFile(const char* path,
                                std::vector<TopoDS_Shape>& shapes,
                                std::vector<std::string>& names,
                                std::vector<TopoDS_Shape>* outSpineWires,
                                std::vector<JsonFrontPlaneInfo>* outFrontPlanes,
                                std::vector<CabinetInfo>* outCabinets)
{
    shapes.clear();
    names.clear();
    if (outSpineWires != NULL)
    {
        outSpineWires->clear();
    }
    if (outFrontPlanes != NULL)
    {
        outFrontPlanes->clear();
    }
    if (outCabinets != NULL)
    {
        outCabinets->clear();
    }
    if (path == NULL || path[0] == '\0')
    {
        return ImportResult::FormatError;
    }

    const char* dot = strrchr(path, '.');
    if (dot == NULL || (_stricmp(dot, ".txt") != 0 && _stricmp(dot, ".json") != 0))
    {
        return ImportResult::UnknownType;
    }

    if (JsonCabinetTest(path, shapes, names, outSpineWires, outFrontPlanes, outCabinets) != 0 ||
        shapes.empty())
    {
        return ImportResult::FormatError;
    }
    return ImportResult::Success;
}

// ----------------------------------------------------------------------------
// 文件 -> 导入：选择任意文件，txt/json 按 JSON 格式生成几何并显示
void COCCTViewer::onImport()
{
    wchar_t file[MAX_PATH] = L"";
    OPENFILENAMEW ofn = {};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner   = m_hWnd;
    ofn.lpstrFilter = L"所有文件 (*.*)\0*.*\0文本/JSON 文件 (*.txt;*.json)\0*.txt;*.json\0";
    ofn.lpstrFile   = file;
    ofn.nMaxFile    = MAX_PATH;
    ofn.nFilterIndex = 1;
    ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (!GetOpenFileNameW(&ofn))
    {
        return;     // 用户取消
    }

    // 导入接口使用窄路径（文件读取走系统代码页），按 ACP 转换
    char pathA[MAX_PATH * 4] = {};
    WideCharToMultiByte(CP_ACP, 0, file, -1, pathA, (int)sizeof(pathA), NULL, NULL);

    std::vector<TopoDS_Shape> shapes;
    std::vector<std::string> names;
    // 扫掠节点的脊线（3D 路径曲线，红色置顶显示，不计算遮挡）
    std::vector<TopoDS_Shape> spineWires;
    // 各对象 ParamTable 的前置平面信息（FrontPlnDir / FrontPlnPt，属性页显示）
    std::vector<JsonFrontPlaneInfo> frontPlanes;
    // 各 Cabinet 的摘要信息（菜单"分组"的数据来源，导入后不再重新解析文件）
    std::vector<CabinetInfo> cabinets;
    const ImportResult result = ImportGeometryFile(pathA, shapes, names, &spineWires, &frontPlanes,
                                                   &cabinets);
    if (result == ImportResult::UnknownType)
    {
        MessageBoxW(m_hWnd, L"未知文件类型，导入失败", L"导入", MB_ICONERROR | MB_OK);
        return;
    }
    if (result != ImportResult::Success)
    {
        MessageBoxW(m_hWnd, L"导入失败", L"导入", MB_ICONERROR | MB_OK);
        return;
    }

    // 清空旧的几何数据，只保留本次导入结果
    RemoveAll();
    SetAxonometricShapes(shapes);
    SetCabinets(cabinets);

    // 与主程序一致的显示规则：Ground 灰色线框、FaceInfo 黄色线框，其余实体着色；名称进入属性页
    for (size_t i = 0; i < shapes.size(); ++i)
    {
        const std::string& nm = (i < names.size()) ? names[i] : std::string();
        const bool isGround = (nm.size() >= 6 && nm.compare(0, 6, "Ground") == 0);
        const bool isFace   = (nm.size() >= 8 && nm.compare(0, 8, "FaceInfo") == 0);
        const char* namePtr = nm.empty() ? NULL : nm.c_str();
        if (isGround)
            // 地面线用灰色，避免与红色扫掠脊线混淆
            DisplayShape(shapes[i], Quantity_Color(Quantity_NOC_GRAY50), AIS_WireFrame, namePtr);
        else if (isFace)
            DisplayShape(shapes[i], Quantity_Color(Quantity_NOC_YELLOW), AIS_WireFrame, namePtr);
        else
            DisplayShape(shapes[i], Quantity_Color(Quantity_NOC_STEELBLUE), AIS_Shaded, namePtr);

        // 该对象的 JSON 参数表前置平面（FrontPlnDir / FrontPlnPt）进入属性页
        if (i < frontPlanes.size())
        {
            const JsonFrontPlaneInfo& frontPlane = frontPlanes[i];
            SetLastShapeFrontPlane(frontPlane.hasDir, frontPlane.dir,
                                   frontPlane.hasPt, frontPlane.pt);
        }
    }
    // 扫掠脊线：红色线框置于顶层显示，不做遮挡计算（不做 HLR 消隐），
    // 位于扫掠体内部的脊线段同样完整可见
    for (size_t i = 0; i < spineWires.size(); ++i)
    {
        const std::string name = u8"Sweep 脊线 #" + std::to_string(i + 1);
        DisplayShapeOnTop(spineWires[i], Quantity_Color(Quantity_NOC_RED),
                          AIS_WireFrame, name.c_str());
    }
    FitAll();
}

// ----------------------------------------------------------------------------
// 图纸 -> 轴测图：弹出保存对话框选择路径/文件名/类型，按扩展名导出 PDF 或 DXF
void COCCTViewer::onExportAxonometric()
{
    // 优先使用显式设置的模型；未设置时回退到当前视图中显示的拓扑形状
    std::vector<TopoDS_Shape> shapes = m_axonometricShapes;
    if (shapes.empty())
    {
        for (size_t i = 0; i < m_displayed.size(); ++i)
        {
            if (!m_displayed[i].IsNull() && !m_displayed[i]->Shape().IsNull())
            {
                shapes.push_back(m_displayed[i]->Shape());
            }
        }
    }
    if (shapes.empty())
    {
        MessageBoxW(m_hWnd, L"当前没有可导出的模型。", L"轴测图", MB_ICONINFORMATION | MB_OK);
        return;
    }

    wchar_t file[MAX_PATH] = L"cabinet_axonometric";
    OPENFILENAMEW ofn = {};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner   = m_hWnd;
    ofn.lpstrFilter = L"PDF 文件 (*.pdf)\0*.pdf\0DXF 文件 (*.dxf)\0*.dxf\0";
    ofn.lpstrFile   = file;
    ofn.nMaxFile    = MAX_PATH;
    ofn.lpstrDefExt = L"pdf";
    ofn.nFilterIndex = 1;
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (!GetSaveFileNameW(&ofn))
    {
        return;     // 用户取消
    }

    // 文件类型：优先取用户输入的扩展名，无扩展名时按所选过滤器补全
    std::wstring wpath(file);
    std::wstring ext;
    const size_t dot = wpath.find_last_of(L'.');
    if (dot != std::wstring::npos)
    {
        ext = wpath.substr(dot);
    }
    if (_wcsicmp(ext.c_str(), L".pdf") != 0 && _wcsicmp(ext.c_str(), L".dxf") != 0)
    {
        wpath += (ofn.nFilterIndex == 2) ? L".dxf" : L".pdf";
    }

    // 导出接口使用窄路径（dxflib/libharu 走系统代码页），按 ACP 转换
    char pathA[MAX_PATH * 4] = {};
    WideCharToMultiByte(CP_ACP, 0, wpath.c_str(), -1, pathA, (int)sizeof(pathA), NULL, NULL);

    const int ret = ExportAxonometricDrawing(shapes, pathA, u8"橱柜轴测图（等轴测，已消隐）");

    std::wstring msg;
    if (ret == 0)
    {
        msg = L"轴测图已生成：\n" + wpath;
        MessageBoxW(m_hWnd, msg.c_str(), L"轴测图", MB_ICONINFORMATION | MB_OK);
    }
    else
    {
        msg = L"轴测图生成失败：\n" + wpath;
        MessageBoxW(m_hWnd, msg.c_str(), L"轴测图", MB_ICONERROR | MB_OK);
    }
}

// ----------------------------------------------------------------------------
// 分组 -> 柜体分组：对导入阶段已保存的柜体信息按前置平面分组（CAlgorithm::GroupCabinets），
// 不同组分配 A、B、C … 编号，并把编号以文字标注到组内每个柜体上。
// 全程只使用 m_cabinets，不重新读取任何文件。
void COCCTViewer::onGroupCabinets()
{
    if (m_cabinets.empty())
    {
        MessageBoxW(m_hWnd, L"当前没有柜体数据，请先通过\"文件 -> 导入\"导入 txt/json 文件。",
                    L"分组", MB_ICONINFORMATION | MB_OK);
        return;
    }

    // 算法只写回 groupID，直接作用于已保存的数据
    CAlgorithm::GroupCabinets(m_cabinets);

    // 先清除上一次的编号文字，避免重复叠加
    clearGroupLabels();

    int groupCount = 0;
    size_t labelled = 0;
    std::cout << "\n--- 柜体分组结果 ---" << std::endl;
    for (size_t i = 0; i < m_cabinets.size(); ++i)
    {
        const CabinetInfo& info = m_cabinets[i];
        if (info.groupID > groupCount)
            groupCount = info.groupID;

        std::string code = "--";
        if (info.groupID > 0)
        {
            code = GroupCode(info.groupID);
            // 编号文字标注在柜体几何包围盒中心（Topmost 图层，始终可见）
            if (info.hasLabelPos)
            {
                const std::string labelName = u8"分组编号 " + code;
                Handle(AIS_TextLabel) label =
                    DisplayText(info.labelPos, TCollection_AsciiString(code.c_str()),
                                Quantity_Color(Quantity_NOC_RED), 60.0, labelName.c_str());
                if (!label.IsNull())
                {
                    m_groupLabels.push_back(label);
                    ++labelled;
                }
            }
        }
        std::cout << "  柜体[" << (i + 1) << "] 组=" << code
                  << "  Label=" << info.label << "  名称=" << info.name << std::endl;
    }
    if (!m_context.IsNull())
    {
        m_context->UpdateCurrentViewer();   // 立即把新增的文字标注送入视图刷新
    }
    Redraw();
    std::cout << "分组完成：柜体=" << m_cabinets.size() << "  组数=" << groupCount
              << "  编号标注=" << labelled << std::endl;
}

// ----------------------------------------------------------------------------
// 清除分组编号文字（重新分组或重新导入时调用）
void COCCTViewer::clearGroupLabels()
{
    if (m_context.IsNull())
    {
        m_groupLabels.clear();
        return;
    }
    for (size_t i = 0; i < m_groupLabels.size(); ++i)
    {
        if (m_groupLabels[i].IsNull())
            continue;
        m_context->Remove(m_groupLabels[i], Standard_False);
        m_names.erase(m_groupLabels[i].get());   // 名称表同步清理，避免残留失效指针
    }
    m_groupLabels.clear();
}

// ----------------------------------------------------------------------------
// 消息循环：PeekMessage 取消息后立即渲染一帧（OCCT 场景 + ImGui 属性页），
// 空闲时等待消息或最多 10ms，既保证交互响应又避免空转占满 CPU
int COCCTViewer::Run()
{
    if (m_hWnd == NULL)
    {
        return -1;
    }

    MSG msg = {};
    for (;;)
    {
        while (PeekMessageW(&msg, NULL, 0, 0, PM_REMOVE))
        {
            if (msg.message == WM_QUIT)
            {
                return static_cast<int>(msg.wParam);
            }
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
            if (m_hWnd == NULL)
            {
                return static_cast<int>(msg.wParam);    // 窗口已销毁
            }
        }

        renderFrame();

        if (m_hWnd == NULL)
        {
            return 0;
        }
        ::MsgWaitForMultipleObjectsEx(0, NULL, 10, QS_ALLINPUT, MWMO_INPUTAVAILABLE);
    }
}

// ----------------------------------------------------------------------------
// 静态窗口过程：把 HWND 映射回 COCCTViewer 实例后分发
LRESULT CALLBACK COCCTViewer::wndProcThunk(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    COCCTViewer* self = reinterpret_cast<COCCTViewer*>(GetWindowLongPtrW(hWnd, GWLP_USERDATA));
    if (self == NULL)
    {
        return DefWindowProcW(hWnd, msg, wParam, lParam);
    }
    return self->onMessage(hWnd, msg, wParam, lParam);
}

// ----------------------------------------------------------------------------
// 窗口消息处理：ImGui 先接收输入；当 ImGui 占用鼠标/键盘时不再转给 OCCT 视图
LRESULT COCCTViewer::onMessage(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    if (m_imguiReady)
    {
        ImGui_ImplWin32_WndProcHandler(hWnd, msg, wParam, lParam);
    }

    switch (msg)
    {
    case WM_COMMAND:
        if (LOWORD(wParam) == kCmdImport)
        {
            onImport();
            return 0;
        }
        if (LOWORD(wParam) == kCmdExportAxonometric)
        {
            onExportAxonometric();
            return 0;
        }
        if (LOWORD(wParam) == kCmdGroupCabinets)
        {
            onGroupCabinets();
            return 0;
        }
        break;
    case WM_PAINT:
    {
        // 画面由 Run() 循环统一渲染，这里只需校验重绘区域，避免闪烁
        PAINTSTRUCT ps;
        BeginPaint(hWnd, &ps);
        EndPaint(hWnd, &ps);
        return 0;
    }
    case WM_ERASEBKGND:
        return 1;               // 禁止系统擦背景，OpenGL 自行清屏

    case WM_SIZE:
        onSize();
        return 0;

    case WM_LBUTTONDOWN:
        if (imguiWantsMouse())
        {
            return 0;           // 点击落在 ImGui 面板上，交给 ImGui 处理
        }
        SetCapture(hWnd);
        onLButtonDown(GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam));
        return 0;
    case WM_LBUTTONUP:
        ReleaseCapture();
        if (!imguiWantsMouse())
        {
            onLButtonUp(GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam));
        }
        else
        {
            m_lDown = false;
        }
        return 0;
    case WM_RBUTTONDOWN:
        if (imguiWantsMouse())
        {
            return 0;
        }
        SetCapture(hWnd);
        m_rDown = true;
        m_lastX = GET_X_LPARAM(lParam);
        m_lastY = GET_Y_LPARAM(lParam);
        return 0;
    case WM_RBUTTONUP:
        ReleaseCapture();
        m_rDown = false;
        return 0;
    case WM_MBUTTONDOWN:
        if (imguiWantsMouse())
        {
            return 0;
        }
        SetCapture(hWnd);
        m_mDown = true;
        m_lastX = GET_X_LPARAM(lParam);
        m_lastY = GET_Y_LPARAM(lParam);
        return 0;
    case WM_MBUTTONUP:
        ReleaseCapture();
        m_mDown = false;
        return 0;
    case WM_MOUSEMOVE:
        onMouseMove(GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), wParam);
        return 0;
    case WM_MOUSEWHEEL:
        if (!imguiWantsMouse())
        {
            onMouseWheel(GET_WHEEL_DELTA_WPARAM(wParam));
        }
        return 0;
    case WM_KEYDOWN:
        if (!imguiWantsKeyboard())
        {
            onKeyDown(wParam);
        }
        return 0;

    case WM_CLOSE:
        destroy();              // 先释放 OCCT / ImGui 资源，内部再 DestroyWindow
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hWnd, msg, wParam, lParam);
}

// ----------------------------------------------------------------------------
void COCCTViewer::onLButtonDown(int x, int y)
{
    m_lDown = true;
    m_dragging = false;         // 尚未拖动：松开时若仍未拖动则视为单击选中
    m_downX = x;
    m_downY = y;
    m_lastX = x;
    m_lastY = y;
    if (!m_view.IsNull())
    {
        m_view->StartRotation(x, y);
    }
}

// ----------------------------------------------------------------------------
void COCCTViewer::onLButtonUp(int x, int y)
{
    const bool wasClick = m_lDown && !m_dragging;
    m_lDown = false;
    m_lastX = x;
    m_lastY = y;

    if (wasClick)
    {
        pick(x, y);             // 左键单击：拾取并高亮，属性页下一帧自动刷新
    }
}

// ----------------------------------------------------------------------------
// 鼠标移动：左键旋转，右键 / 中键平移；空闲时做悬停预高亮
void COCCTViewer::onMouseMove(int x, int y, WPARAM /*keys*/)
{
    if (m_view.IsNull())
    {
        return;
    }

    if (m_lDown)
    {
        if (!m_dragging && (abs(x - m_downX) > 3 || abs(y - m_downY) > 3))
        {
            m_dragging = true;  // 超过阈值判定为拖动，不再触发选中
        }
        if (m_dragging)
        {
            m_view->Rotation(x, y);
        }
    }
    else if (m_rDown || m_mDown)
    {
        m_view->Pan(x - m_lastX, m_lastY - y);
    }
    else if (!imguiWantsMouse() && !m_context.IsNull())
    {
        // 悬停预高亮（青色），便于确认将要选中的对象
        m_context->MoveTo(x, y, m_view, Standard_False);
    }

    m_lastX = x;
    m_lastY = y;
}

// ----------------------------------------------------------------------------
// 滚轮缩放：向上放大，向下缩小
void COCCTViewer::onMouseWheel(short delta)
{
    if (m_view.IsNull())
    {
        return;
    }
    const double factor = delta > 0 ? 1.15 : 1.0 / 1.15;
    m_view->SetZoom(factor, Standard_True);
}

// ----------------------------------------------------------------------------
// 快捷键：F 全图 / R 重置 / S 着色 / W 线框 / 1-4 标准视图 / Esc 退出
void COCCTViewer::onKeyDown(WPARAM key)
{
    switch (key)
    {
    case VK_ESCAPE:
        SendMessageW(m_hWnd, WM_CLOSE, 0, 0);
        break;
    case 'F':
        FitAll();
        break;
    case 'R':
        if (!m_view.IsNull())
        {
            m_view->Reset();
            FitAll();
        }
        break;
    case 'S':
        SetDisplayModeAll(AIS_Shaded);
        break;
    case 'W':
        SetDisplayModeAll(AIS_WireFrame);
        break;
    case '1':
        SetOrientation(V3d_Xpos);
        break;
    case '2':
        SetOrientation(V3d_Ypos);
        break;
    case '3':
        SetOrientation(V3d_Zpos);
        break;
    case '4':
        SetOrientation(V3d_XposYposZpos);
        break;
    default:
        break;
    }
}

// ----------------------------------------------------------------------------
void COCCTViewer::onSize()
{
    if (!m_view.IsNull())
    {
        m_view->MustBeResized();
        m_view->Redraw();
    }
}

// ============================================================================
// ImGui 覆盖层：与 OCCT 共用同一个 OpenGL 上下文
//   - OCCT 驱动已设置 SetBuffersNoSwap(true)，Redraw 只画到后缓冲
//   - 每帧顺序：OCCT 渲染 -> ImGui 绘制 -> SwapBuffers
// ============================================================================

namespace
{
    // 拓扑类型的中文名称（属性页显示）
    const char* shapeTypeName(TopAbs_ShapeEnum theType)
    {
        switch (theType)
        {
        case TopAbs_COMPOUND:  return u8"COMPOUND（复合体）";
        case TopAbs_COMPSOLID: return u8"COMPSOLID（复合实体）";
        case TopAbs_SOLID:     return u8"SOLID（实体）";
        case TopAbs_SHELL:     return u8"SHELL（壳）";
        case TopAbs_FACE:      return u8"FACE（面）";
        case TopAbs_WIRE:      return u8"WIRE（环）";
        case TopAbs_EDGE:      return u8"EDGE（边）";
        case TopAbs_VERTEX:    return u8"VERTEX（顶点）";
        default:               return u8"SHAPE（形状）";
        }
    }

    const float kPanelWidth = 320.0f;   // 属性页固定宽度

    // 形状是否含壳（复合体包裹单壳时也能识别）
    bool HasShellSubShape(const TopoDS_Shape& shape)
    {
        if (shape.IsNull())
            return false;
        if (shape.ShapeType() == TopAbs_SHELL)
            return true;
        for (TopExp_Explorer it(shape, TopAbs_SHELL); it.More(); it.Next())
            return true;
        return false;
    }

    // 从扫掠壳中提取截面轮廓：
    // 扫掠两端盖是一对法向平行（含反向）且平面间距最大的平面面，取其中一个端盖的外环，
    // 按该端盖平面坐标逐边离散（直线取端点、曲线取 24 段）成 2D 折线。
    bool ExtractShellSectionProfile(const TopoDS_Shape& shape, std::vector<gp_Pnt2d>& poly)
    {
        poly.clear();
        if (shape.IsNull())
            return false;

        struct PlanarFaceInfo
        {
            TopoDS_Face face;
            gp_Pln plane;
            int edgeCount;
        };
        std::vector<PlanarFaceInfo> planarFaces;
        for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
        {
            const TopoDS_Face f = TopoDS::Face(ex.Current());
            BRepAdaptor_Surface surf(f, Standard_True);
            if (surf.GetType() != GeomAbs_Plane)
                continue;
            PlanarFaceInfo info;
            info.face = f;
            info.plane = surf.Plane();
            info.edgeCount = 0;
            for (TopExp_Explorer ee(f, TopAbs_EDGE); ee.More(); ee.Next())
                ++info.edgeCount;
            planarFaces.push_back(info);
        }
        if (planarFaces.empty())
            return false;

        // 优先取“法向平行且平面间距最大”的一对面作为两端盖
        int pick = 0;
        int bestI = -1;
        double bestDist = -1.0;
        for (size_t i = 0; i < planarFaces.size(); ++i)
        {
            const gp_Dir ni = planarFaces[i].plane.Axis().Direction();
            for (size_t j = i + 1; j < planarFaces.size(); ++j)
            {
                const gp_Dir nj = planarFaces[j].plane.Axis().Direction();
                if (fabs(ni.Dot(nj)) < 0.999)
                    continue;
                const gp_Vec v(planarFaces[i].plane.Location(), planarFaces[j].plane.Location());
                const double d = fabs(v.Dot(gp_Vec(ni)));
                if (d > bestDist)
                {
                    bestDist = d;
                    bestI = (int)i;
                }
            }
        }
        if (bestI >= 0 && bestDist > 1.0e-6)
        {
            pick = bestI;
        }
        else
        {
            // 退化情况：取边数最多的平面面（截面环的边数通常多于直纹侧面）
            for (size_t i = 1; i < planarFaces.size(); ++i)
                if (planarFaces[i].edgeCount > planarFaces[pick].edgeCount)
                    pick = (int)i;
        }

        const TopoDS_Face capFace = planarFaces[pick].face;
        TopoDS_Wire outerWire = BRepTools::OuterWire(capFace);
        if (outerWire.IsNull())
        {
            for (TopExp_Explorer we(capFace, TopAbs_WIRE); we.More(); we.Next())
            {
                outerWire = TopoDS::Wire(we.Current());
                break;
            }
        }
        if (outerWire.IsNull())
            return false;

        const gp_Ax3 ax = planarFaces[pick].plane.Position();
        const gp_Dir xDir = ax.XDirection();
        const gp_Dir yDir = ax.YDirection();
        const gp_Pnt origin = ax.Location();

        BRepTools_WireExplorer wex(outerWire);
        for (; wex.More(); wex.Next())
        {
            const TopoDS_Edge edge = wex.Current();
            BRepAdaptor_Curve curve(edge);
            const double t0 = curve.FirstParameter();
            const double t1 = curve.LastParameter();
            const bool reversed = (edge.Orientation() == TopAbs_REVERSED);
            const bool isLine = (curve.GetType() == GeomAbs_Line);
            const int samples = isLine ? 1 : 24;
            for (int k = 0; k <= samples; ++k)
            {
                const double ratio = (double)k / (double)samples;
                const double u = reversed ? (t1 - (t1 - t0) * ratio)
                                          : (t0 + (t1 - t0) * ratio);
                const gp_Pnt p = curve.Value(u);
                const gp_Vec v(origin, p);
                const gp_Pnt2d q(v.Dot(gp_Vec(xDir)), v.Dot(gp_Vec(yDir)));
                if (!poly.empty() && poly.back().Distance(q) < 1.0e-9)
                    continue;
                poly.push_back(q);
            }
        }
        if (poly.size() > 2 && poly.front().Distance(poly.back()) < 1.0e-7)
            poly.pop_back();
        return poly.size() >= 3;
    }

    // 属性页内绘制 2D 截面轮廓预览（自动等比缩放并居中，Y 轴向上）
    void DrawSectionProfilePreview(const std::vector<gp_Pnt2d>& poly)
    {
        if (poly.size() < 2)
            return;

        double minU = poly[0].X(), maxU = minU;
        double minV = poly[0].Y(), maxV = minV;
        for (size_t i = 1; i < poly.size(); ++i)
        {
            if (poly[i].X() < minU) minU = poly[i].X();
            if (poly[i].X() > maxU) maxU = poly[i].X();
            if (poly[i].Y() < minV) minV = poly[i].Y();
            if (poly[i].Y() > maxV) maxV = poly[i].Y();
        }
        const double spanU = maxU - minU;
        const double spanV = maxV - minV;

        float canvasW = ImGui::GetContentRegionAvail().x;
        if (canvasW < 80.0f)
            canvasW = 80.0f;
        const float canvasH = 180.0f;
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 p1(p0.x + canvasW, p0.y + canvasH);

        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(p0, p1, IM_COL32(24, 26, 30, 255), 4.0f);
        draw->AddRect(p0, p1, IM_COL32(90, 95, 105, 255), 4.0f);

        const double margin = 12.0;
        const double availW = (double)canvasW - 2.0 * margin;
        const double availH = (double)canvasH - 2.0 * margin;
        double scale = 1.0;
        if (spanU > 1.0e-9 || spanV > 1.0e-9)
        {
            const double sx = (spanU > 1.0e-9) ? availW / spanU : availW;
            const double sy = (spanV > 1.0e-9) ? availH / spanV : availH;
            scale = (sx < sy) ? sx : sy;
        }
        const double cu = (minU + maxU) * 0.5;
        const double cv = (minV + maxV) * 0.5;
        const float cx = p0.x + canvasW * 0.5f;
        const float cy = p0.y + canvasH * 0.5f;

        for (size_t i = 0; i < poly.size(); ++i)
        {
            const gp_Pnt2d& a = poly[i];
            const gp_Pnt2d& b = poly[(i + 1) % poly.size()];
            const ImVec2 pa(cx + (float)((a.X() - cu) * scale),
                            cy - (float)((a.Y() - cv) * scale));
            const ImVec2 pb(cx + (float)((b.X() - cu) * scale),
                            cy - (float)((b.Y() - cv) * scale));
            draw->AddLine(pa, pb, IM_COL32(90, 200, 255, 255), 1.5f);
        }

        ImGui::Dummy(ImVec2(canvasW, canvasH));
        ImGui::Text(u8"轮廓段数：%d（闭合预览）", (int)poly.size());
    }
}

// ----------------------------------------------------------------------------
// 首次渲染时初始化 ImGui（此时 OCCT 已创建 GL 上下文，可安全加载 GL 函数）
void COCCTViewer::initImGui()
{
    if (m_imguiReady || m_hWnd == NULL || m_view.IsNull())
    {
        return;
    }

    Handle(OpenGl_Context) glCtx = m_driver->GetSharedContext();
    if (glCtx.IsNull() || !glCtx->MakeCurrent())
    {
        return;                 // 上下文未就绪，下一帧再试
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = NULL;      // 不生成 imgui.ini
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    // 中文字体：优先微软雅黑，缺失时回退内置字体
    ImFontConfig fontCfg;
    fontCfg.OversampleH = 2;
    fontCfg.OversampleV = 2;
    if (io.Fonts->AddFontFromFileTTF("C:\\Windows\\Fonts\\msyh.ttc", 17.0f, &fontCfg,
                                     io.Fonts->GetGlyphRangesChineseSimplifiedCommon()) == NULL)
    {
        io.Fonts->AddFontDefault();
    }

    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 4.0f;
    style.FrameRounding = 3.0f;
    style.WindowBorderSize = 1.0f;

    ImGui_ImplWin32_Init(m_hWnd);
    ImGui_ImplOpenGL3_Init(NULL);   // 由后端按上下文版本自动选择 GLSL 版本

    m_imguiReady = true;
}

// ----------------------------------------------------------------------------
void COCCTViewer::shutdownImGui()
{
    if (!m_imguiReady)
    {
        return;
    }

    Handle(OpenGl_Context) glCtx = m_driver.IsNull() ? Handle(OpenGl_Context)()
                                                     : m_driver->GetSharedContext();
    if (!glCtx.IsNull())
    {
        glCtx->MakeCurrent();   // 释放 GL 资源前需绑定上下文
    }
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    m_imguiReady = false;
}

// ----------------------------------------------------------------------------
// 渲染一帧：OCCT 场景 + ImGui 属性页，最后统一交换前后缓冲
void COCCTViewer::renderFrame()
{
    if (m_view.IsNull())
    {
        return;
    }

    m_view->Redraw();           // OCCT 渲染（SetBuffersNoSwap(true) 后不交换缓冲）
    if (!m_imguiReady)
    {
        initImGui();
        if (!m_imguiReady)
        {
            return;
        }
    }

    Handle(OpenGl_Context) glCtx = m_driver->GetSharedContext();
    if (glCtx.IsNull() || !glCtx->MakeCurrent())
    {
        return;
    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplWin32_NewFrame();
    ImGui::NewFrame();
    drawPropertyPanel();
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    glCtx->SwapBuffers();       // 统一提交：3D 场景 + 属性页一次显示
}

// ----------------------------------------------------------------------------
// 左键单击拾取：命中则替换当前选择（OCCT 自动高亮），未命中则清空选择
void COCCTViewer::pick(int x, int y)
{
    if (m_context.IsNull() || m_view.IsNull())
    {
        return;
    }

    m_context->MoveTo(x, y, m_view, Standard_False);
    if (m_context->HasDetected())
    {
        m_context->SelectDetected(AIS_SelectionScheme_Replace);
    }
    else
    {
        m_context->ClearSelected(Standard_False);
    }
}

// ----------------------------------------------------------------------------
bool COCCTViewer::imguiWantsMouse() const
{
    return m_imguiReady && ImGui::GetIO().WantCaptureMouse;
}

// ----------------------------------------------------------------------------
bool COCCTViewer::imguiWantsKeyboard() const
{
    return m_imguiReady && ImGui::GetIO().WantCaptureKeyboard;
}

// ----------------------------------------------------------------------------
const char* COCCTViewer::objectName(const Handle(AIS_InteractiveObject)& obj) const
{
    if (obj.IsNull())
    {
        return u8"未命名对象";
    }
    std::map<const AIS_InteractiveObject*, std::string>::const_iterator it = m_names.find(obj.get());
    if (it == m_names.end() || it->second.empty())
    {
        return u8"未命名对象";
    }
    return it->second.c_str();
}

// ----------------------------------------------------------------------------
Handle(AIS_InteractiveObject) COCCTViewer::currentSelected() const
{
    if (m_context.IsNull())
    {
        return Handle(AIS_InteractiveObject)();
    }
    m_context->InitSelected();
    if (!m_context->MoreSelected())
    {
        return Handle(AIS_InteractiveObject)();
    }
    return m_context->SelectedInteractive();
}

// ----------------------------------------------------------------------------
// 右侧固定属性页：每帧读取当前选择，选中变化后内容自动刷新
void COCCTViewer::drawPropertyPanel()
{
    if (m_context.IsNull())
    {
        return;
    }

    const ImGuiIO& io = ImGui::GetIO();
    const float width = (io.DisplaySize.x > kPanelWidth * 1.5f) ? kPanelWidth : io.DisplaySize.x * 0.4f;

    ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - width - 12.0f, 12.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(width, io.DisplaySize.y - 24.0f), ImGuiCond_Always);
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize
                                 | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings;

    if (!ImGui::Begin(u8"属性", NULL, flags))
    {
        ImGui::End();
        return;
    }

    Handle(AIS_InteractiveObject) sel = currentSelected();
    if (sel.IsNull())
    {
        ImGui::TextWrapped(u8"未选中对象。");
        ImGui::Separator();
        ImGui::TextWrapped(u8"操作提示：");
        ImGui::BulletText(u8"左键单击模型：选中并高亮");
        ImGui::BulletText(u8"左键拖动：旋转视图");
        ImGui::BulletText(u8"右键 / 中键拖动：平移视图");
        ImGui::BulletText(u8"滚轮：缩放视图");
        ImGui::BulletText(u8"单击空白处：取消选中");
        ImGui::End();
        return;
    }

    // ---- 基本信息 ----
    ImGui::Text(u8"名称：%s", objectName(sel));
    ImGui::Text(u8"类型：%s", sel->DynamicType()->Name());

    const int mode = sel->DisplayMode();
    ImGui::Text(u8"显示模式：%s", mode == AIS_Shaded ? u8"着色" : u8"线框");

    Quantity_Color color;
    sel->Color(color);
    ImGui::Text(u8"颜色：R %.3f  G %.3f  B %.3f",
                static_cast<double>(color.Red()),
                static_cast<double>(color.Green()),
                static_cast<double>(color.Blue()));

    const double transparency = sel->Transparency();
    ImGui::Text(u8"透明度：%.2f", transparency);

    ImGui::Text(u8"选中数量：%d", m_context->NbSelected());

    ImGui::Separator();

    // ---- JSON 参数表：前置平面（ParamTable.FrontPlnDir / ParamTable.FrontPlnPt）----
    std::map<const AIS_InteractiveObject*, FrontPlaneInfo>::const_iterator frontIt =
        m_frontPlanes.find(sel.get());
    if (frontIt != m_frontPlanes.end() &&
        (frontIt->second.hasDir || frontIt->second.hasPt))
    {
        const FrontPlaneInfo& frontPlane = frontIt->second;
        if (ImGui::CollapsingHeader(u8"前置平面", ImGuiTreeNodeFlags_DefaultOpen))
        {
            if (frontPlane.hasDir)
                ImGui::Text(u8"FrontPlnDir：%.6g, %.6g, %.6g",
                            static_cast<double>(frontPlane.dir.X()),
                            static_cast<double>(frontPlane.dir.Y()),
                            static_cast<double>(frontPlane.dir.Z()));
            else
                ImGui::TextWrapped(u8"FrontPlnDir：未提供");
            if (frontPlane.hasPt)
                ImGui::Text(u8"FrontPlnPt：%.6g, %.6g, %.6g",
                            static_cast<double>(frontPlane.pt.X()),
                            static_cast<double>(frontPlane.pt.Y()),
                            static_cast<double>(frontPlane.pt.Z()));
            else
                ImGui::TextWrapped(u8"FrontPlnPt：未提供");
        }
        ImGui::Separator();
    }

    // ---- 几何属性（仅 AIS_Shape 有拓扑形状）----
    Handle(AIS_Shape) aisShape = Handle(AIS_Shape)::DownCast(sel);
    if (!aisShape.IsNull() && !aisShape->Shape().IsNull())
    {
        const TopoDS_Shape& shape = aisShape->Shape();
        ImGui::Text(u8"形状类型：%s", shapeTypeName(shape.ShapeType()));

        Bnd_Box box;
        BRepBndLib::Add(shape, box);
        if (!box.IsVoid())
        {
            Standard_Real xmin = 0.0, ymin = 0.0, zmin = 0.0;
            Standard_Real xmax = 0.0, ymax = 0.0, zmax = 0.0;
            box.Get(xmin, ymin, zmin, xmax, ymax, zmax);

            if (ImGui::CollapsingHeader(u8"包围盒", ImGuiTreeNodeFlags_DefaultOpen))
            {
                ImGui::Text(u8"最小点：%.3f, %.3f, %.3f",
                            static_cast<double>(xmin), static_cast<double>(ymin), static_cast<double>(zmin));
                ImGui::Text(u8"最大点：%.3f, %.3f, %.3f",
                            static_cast<double>(xmax), static_cast<double>(ymax), static_cast<double>(zmax));
                ImGui::Text(u8"尺寸：%.3f x %.3f x %.3f",
                            static_cast<double>(xmax - xmin),
                            static_cast<double>(ymax - ymin),
                            static_cast<double>(zmax - zmin));
            }
        }

        int nbSolids = 0, nbFaces = 0, nbEdges = 0, nbVerts = 0;
        for (TopExp_Explorer it(shape, TopAbs_SOLID); it.More(); it.Next())  { ++nbSolids; }
        for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next())   { ++nbFaces; }
        for (TopExp_Explorer it(shape, TopAbs_EDGE); it.More(); it.Next())   { ++nbEdges; }
        for (TopExp_Explorer it(shape, TopAbs_VERTEX); it.More(); it.Next()) { ++nbVerts; }

        if (ImGui::CollapsingHeader(u8"拓扑统计", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Text(u8"实体：%d", nbSolids);
            ImGui::Text(u8"面：%d", nbFaces);
            ImGui::Text(u8"边：%d", nbEdges);
            ImGui::Text(u8"顶点：%d", nbVerts);
        }

        // ---- Sweep 壳的截面轮廓（对象名含 "Sweep" 且形状为壳/含壳复合体）----
        const char* selName = objectName(sel);
        const bool isSweepObject = (selName != NULL && strstr(selName, "Sweep") != NULL);
        const bool isShellShape = (shape.ShapeType() == TopAbs_SHELL) ||
                                  ((shape.ShapeType() == TopAbs_COMPOUND) && HasShellSubShape(shape));
        if (isSweepObject && isShellShape)
        {
            if (ImGui::CollapsingHeader(u8"截面轮廓", ImGuiTreeNodeFlags_DefaultOpen))
            {
                std::vector<gp_Pnt2d> profile;
                if (ExtractShellSectionProfile(shape, profile))
                    DrawSectionProfilePreview(profile);
                else
                    ImGui::TextWrapped(u8"未能从该壳中提取到截面轮廓。");
            }
        }
    }
    else
    {
        ImGui::TextWrapped(u8"该对象不是拓扑形状，无几何属性。");
    }

    ImGui::End();
}
