#include "Tests.h"
#include "Viewer.h"
#include "Algorithm.h"

int main(int argc, char** argv)
{
    // 自动化验证入口（不打开界面）：
    //   ProjectOCCT.exe --import-test <文件>
    // 按与"文件 -> 导入"相同的逻辑判断文件类型并尝试 JSON 导入。
    if (argc >= 3 && std::string(argv[1]) == "--import-test")
    {
        std::vector<TopoDS_Shape> importShapes;
        std::vector<std::string> importNames;
        std::vector<JsonFrontPlaneInfo> importFrontPlanes;
        std::vector<CabinetStructureError> importStructureErrors;
        const ImportResult r = ImportGeometryFile(argv[2], importShapes, importNames,
                                                 NULL, &importFrontPlanes, NULL, NULL,
                                                 &importStructureErrors);
        if (r == ImportResult::Success)
        {
            size_t dirCount = 0, ptCount = 0;
            for (size_t i = 0; i < importFrontPlanes.size(); ++i)
            {
                if (importFrontPlanes[i].hasDir)
                    ++dirCount;
                if (importFrontPlanes[i].hasPt)
                    ++ptCount;
            }
            std::cout << "导入成功：生成对象数=" << importShapes.size()
                      << " 前置平面条目=" << importFrontPlanes.size()
                      << "（FrontPlnDir=" << dirCount
                      << " FrontPlnPt=" << ptCount << "）"
                      << " 结构错误=" << importStructureErrors.size() << std::endl;
            for (size_t i = 0; i < importStructureErrors.size(); ++i)
            {
                std::cout << "  结构错误[" << (i + 1) << "] " << importStructureErrors[i].name
                          << " -> " << importStructureErrors[i].reason << std::endl;
            }
            return 0;
        }
        if (r == ImportResult::UnknownType)
        {
            std::cout << "未知文件类型，导入失败" << std::endl;
        }
        else
        {
            std::cout << "导入失败" << std::endl;
        }
        return -1;
    }

    // 自动化验证入口（不打开界面）：
    //   ProjectOCCT.exe --group-test <文件>
    // 导入 JSON 后直接调用柜体分组算法，打印每个柜体的分组编号，用于核对分组结果。
    if (argc >= 3 && std::string(argv[1]) == "--group-test")
    {
        std::vector<TopoDS_Shape> groupShapes;
        std::vector<std::string> groupNames;
        std::vector<CabinetInfo> groupCabinets;
        JsonCabinetTest(argv[2], groupShapes, groupNames, NULL, NULL, &groupCabinets);
        if (groupCabinets.empty())
        {
            std::cout << "分组验证失败：未解析到 Cabinet 数据" << std::endl;
            return -1;
        }
        CAlgorithm::GroupCabinets(groupCabinets, groupShapes);
        int maxGroup = 0;
        for (size_t i = 0; i < groupCabinets.size(); ++i)
        {
            const CabinetInfo& info = groupCabinets[i];
            if (info.groupID > maxGroup)
                maxGroup = info.groupID;
            std::string code = (info.groupID > 0) ? GroupCode(info.groupID)
                                                  : std::string("--");
            if (info.isLine)
            {
                // 线条可同时属于多个分组
                code = u8"线条(";
                for (size_t g = 0; g < info.lineGroupIDs.size(); ++g)
                {
                    if (g > 0)
                        code += ",";
                    code += GroupCode(info.lineGroupIDs[g]);
                }
                code += (info.lineGroupIDs.empty() ? u8"未归属)" : ")");
            }
            std::cout << "Cabinet[" << info.cabinetNumber << "] 组=" << code
                      << "  可标注=" << (info.hasLabelPos ? "是" : "否")
                      << "  标注点=(" << info.labelPos.X() << ", " << info.labelPos.Y() << ", "
                      << info.labelPos.Z() << ")  Label=" << info.label << std::endl;
            if (info.hasBox)
                std::cout << "    box=(" << info.boxMin.X() << ", " << info.boxMin.Y() << ", "
                          << info.boxMin.Z() << ")-(" << info.boxMax.X() << ", "
                          << info.boxMax.Y() << ", " << info.boxMax.Z() << ")" << std::endl;
        }
        std::cout << "分组验证：柜体=" << groupCabinets.size() << " 组数=" << maxGroup << std::endl;
        return 0;
    }

    // 自动化验证入口（不打开界面）：
    //   ProjectOCCT.exe --axo-test <输入JSON> <输出PDF> <输出DXF>
    // 按两种文件类型各导出一次，用于确认 PDF / DXF 生成链路正常。
    if (argc >= 5 && std::string(argv[1]) == "--axo-test")
    {
        std::vector<TopoDS_Shape> testShapes;
        std::vector<std::string> testNames;
        JsonCabinetTest(argv[2], testShapes, testNames);
        if (testShapes.empty())
        {
            std::cout << "轴测图导出验证失败：未生成任何模型" << std::endl;
            return -1;
        }
        const char* title = u8"橱柜轴测图（等轴测，已消隐）";
        const int retPdf = ExportAxonometricDrawing(testShapes, argv[3], title);
        const int retDxf = ExportAxonometricDrawing(testShapes, argv[4], title);
        std::cout << "轴测图导出验证：PDF=" << (retPdf == 0 ? "OK" : "FAIL")
                  << " DXF=" << (retDxf == 0 ? "OK" : "FAIL") << std::endl;
        return (retPdf == 0 && retDxf == 0) ? 0 : -1;
    }

    // 自动化验证入口（不打开界面）：
    //   ProjectOCCT.exe --elev-test <输入JSON> <输出PDF> <输出DXF>
    // 导入后先分组，再分别导出 PDF / DXF 立面图，用于确认合并排布与文字标注正常。
    if (argc >= 5 && std::string(argv[1]) == "--elev-test")
    {
        std::vector<TopoDS_Shape> elevShapes;
        std::vector<std::string> elevNames;
        std::vector<CabinetInfo> elevCabinets;
        JsonCabinetTest(argv[2], elevShapes, elevNames, NULL, NULL, &elevCabinets);
        if (elevShapes.empty() || elevCabinets.empty())
        {
            std::cout << "立面图导出验证失败：未生成任何模型或柜体信息" << std::endl;
            return -1;
        }
        CAlgorithm::GroupCabinets(elevCabinets, elevShapes);
        const int retPdf = ExportElevationDrawings(elevShapes, elevCabinets, argv[3]);
        const int retDxf = ExportElevationDrawings(elevShapes, elevCabinets, argv[4]);
        std::cout << "立面图导出验证：PDF=" << (retPdf == 0 ? "OK" : "FAIL")
                  << " DXF=" << (retDxf == 0 ? "OK" : "FAIL") << std::endl;
        return (retPdf == 0 && retDxf == 0) ? 0 : -1;
    }

    OCCT_Test();

    // 带孔棱柱测试：BuildFaceWithHoles 生成带孔面 + MakePrism 拉伸成棱柱
    BuildHollowPrismTest();

    // 倾斜平面真实数据测试
    BuildFaceOnInclinedPlaneTest();

    // L型扫掠 DXF 测试（L型脊线 + 真实截面，详见 LineSweepDXFTest）
    LineSweepDXFTest();

    // 乱序轨迹段扫掠 DXF 测试（3段乱序Segment重排为U型开口轮廓后扫掠）
    UnorderedPathSweepDXFTest();

    // 收集各测试生成的模型，用于视图显示
    std::vector<TopoDS_Shape> viewShapes;

    // 收集 JSON 包围盒中 PlaneInfo 对应的红色交叉线
    std::vector<TopoDS_Shape> boxCrossShapes;

    // 收集 JSON 包围盒的编号文字标注（按 JSON 顺序从 1 开始，位于各 box 自身 Y 正方向面中心）
    std::vector<TextViewLabel> boxNumberLabels;

    // 收集同一 GroupID 的 box 合并后的总 box（透明实体 + 虚线边框显示）
    std::vector<TopoDS_Shape> boxGroupShapes;

    // 收集 JSON 中的 Ground 地面线（3D 线段，红色线框显示）
    std::vector<TopoDS_Shape> groundLines;

    // 收集 JSON 中的 FaceInfo 面轮廓线（3D 线段，黄色线框显示）
    std::vector<TopoDS_Shape> faceLines;

    // 只针对 test10.txt 内的数据：不再加载 test3.txt 等其它测试数据文件

    // JSON 线框综合测试（test4.txt：Prism 棱柱 + Sweep 扫掠混合条目，逐条建模汇总）
    // 屏蔽，不用测试
    //{
    //    TopoDS_Shape jsonWireModel;
    //    JsonWireTest("test4.txt", jsonWireModel);
    //}
    if(0)
    {
        TopoDS_Shape jsonWireModel;
        JsonWireTest2("test4.txt", jsonWireModel);
        if (!jsonWireModel.IsNull())
        {
           // viewShapes.push_back(jsonWireModel);
        }
    }

    if (0)
    {
        TestBoxMoveAlgo("test8.txt");
    }

    // 旧 test6 结构（顶层 Box 数组）读取：函数体保留，调用注释掉。
    //{
    //    std::vector<TopoDS_Shape> jsonBoxShapes;
    //    JsonBoxTest("test6.txt", jsonBoxShapes, boxCrossShapes, boxNumberLabels, boxGroupShapes,
    //                groundLines, faceLines);
    //    for (size_t i = 0; i < jsonBoxShapes.size(); ++i)
    //    {
    //        viewShapes.push_back(jsonBoxShapes[i]);
    //    }
    //}

    // JSON 新结构测试（test10.txt：Cabinet/Children 多层 JSON，递归遍历所有 Children 叶子建模；
    // shapes 与 names 一一对应，names 取 ParamTable.Name，供视图属性页显示）
    std::vector<TopoDS_Shape> cabinetShapes;
    std::vector<std::string> cabinetNames;
    // 扫掠节点的脊线（3D 路径曲线，视图中红色置顶显示，不计算遮挡）
    std::vector<TopoDS_Shape> cabinetSpineWires;
    // 各对象 ParamTable 的前置平面信息（FrontPlnDir / FrontPlnPt，与 cabinetShapes 一一对应）
    std::vector<JsonFrontPlaneInfo> cabinetFrontPlanes;
    // 各 Cabinet 的摘要信息（菜单"分组"的数据来源，导入后不再重新解析文件）
    std::vector<CabinetInfo> cabinetInfos;
    // 各对象的 Section 截面轮廓数据（文件原始数据，属性页直接显示，与 cabinetShapes 一一对应）
    std::vector<SectionProfileData> cabinetSectionProfiles;
    JsonCabinetTest("test10.txt", cabinetShapes, cabinetNames, &cabinetSpineWires,
                    &cabinetFrontPlanes, &cabinetInfos, &cabinetSectionProfiles);

    // 轴测图 PDF 测试（libharu）已屏蔽；需要输出 cabinet_axonometric.pdf 时取消下面注释
    // CabinetAxonometricPdfTest("test6.txt", "cabinet_axonometric.pdf", &cabinetShapes, &cabinetNames);

    // Shape 类定义测试（Shape.h：任意方向 Box/Prism/Sweep 经 Get 接口取数建模）
    ShapeClassTest();

    // CShape_Box::CombineBox 合并测试（远离/相交/包含/任意方向，输出 DXF）
    CombineBoxTest();

    // CShape_Box::ExpandBox 外扩/收缩测试（中心不动，半长整体加 dLen；收缩退化则拒绝）
    ExpandBoxTest();

    // ========================================================================
    // 可视化：将上面测试生成的模型显示到 OCCT 视图
    // 交互：左键旋转 / 右键(中键)平移 / 滚轮缩放；F 全图，R 重置，
    //       S 着色，W 线框，1/2/3/4 标准视图，Esc 退出
    // ========================================================================
    if (!viewShapes.empty() || !cabinetShapes.empty())
    {
        COCCTViewer viewer;
        if (viewer.Create(1280, 800, "OCCT 视图 - 测试模型"))
        {
            // 菜单"图纸 -> 轴测图"导出所用的模型（Cabinet 解析结果）
            viewer.SetAxonometricShapes(cabinetShapes);
            // 菜单"分组 -> 柜体分组"所用的柜体信息（导入阶段已保存，点击分组不再读文件）
            viewer.SetCabinets(cabinetInfos);

            viewer.DisplayShapes(viewShapes);
            // 新结构模型：逐个显示并按名称区分线条/实体，名称进入属性页（ParamTable.Name）
            for (size_t i = 0; i < cabinetShapes.size(); ++i)
            {
                const std::string& nm = (i < cabinetNames.size()) ? cabinetNames[i] : std::string();
                const bool isGround = (nm.size() >= 6 && nm.compare(0, 6, "Ground") == 0);
                const bool isFace   = (nm.size() >= 8 && nm.compare(0, 8, "FaceInfo") == 0);
                const char* namePtr = nm.empty() ? NULL : nm.c_str();
                if (isGround)
                    // 地面线用灰色，避免与红色扫掠脊线混淆
                    viewer.DisplayShape(cabinetShapes[i], Quantity_Color(Quantity_NOC_GRAY50),
                                        AIS_WireFrame, namePtr);
                else if (isFace)
                    viewer.DisplayShape(cabinetShapes[i], Quantity_Color(Quantity_NOC_YELLOW),
                                        AIS_WireFrame, namePtr);
                else
                    viewer.DisplayShape(cabinetShapes[i], Quantity_Color(Quantity_NOC_STEELBLUE),
                                        AIS_Shaded, namePtr);

                // 记录该对象在 cabinetShapes 中的下标，双击时据此反查所属 Cabinet
                viewer.SetLastShapeSourceIndex(i);

                // 该对象的 JSON 参数表前置平面（FrontPlnDir / FrontPlnPt）进入属性页
                if (i < cabinetFrontPlanes.size())
                {
                    const JsonFrontPlaneInfo& frontPlane = cabinetFrontPlanes[i];
                    viewer.SetLastShapeFrontPlane(frontPlane.hasDir, frontPlane.dir,
                                                  frontPlane.hasPt, frontPlane.pt);
                }
                // 该对象的 Section 截面轮廓（文件原始数据）进入属性页
                if (i < cabinetSectionProfiles.size() && !cabinetSectionProfiles[i].segments.empty())
                {
                    viewer.SetLastShapeSectionProfile(cabinetSectionProfiles[i]);
                }
            }
            // 扫掠脊线：红色线框置于顶层显示，不做遮挡计算（不做 HLR 消隐），
            // 位于扫掠体内部的脊线段同样完整可见
            for (size_t i = 0; i < cabinetSpineWires.size(); ++i)
            {
                const std::string name = u8"Sweep 脊线 #" + std::to_string(i + 1);
                viewer.DisplayShapeOnTop(cabinetSpineWires[i],
                                         Quantity_Color(Quantity_NOC_RED),
                                         AIS_WireFrame, name.c_str());
            }
            // 包围盒平面交叉线：红色线框叠加显示
            for (size_t i = 0; i < boxCrossShapes.size(); ++i)
            {
                const std::string name = u8"平面交叉线 #" + std::to_string(i + 1);
                viewer.DisplayShape(boxCrossShapes[i],
                                    Quantity_Color(Quantity_NOC_RED), AIS_WireFrame, name.c_str());
            }
            // 包围盒编号：红色文字标注在各自 box 自身 Y 正方向面的中心（按 JSON 顺序从 1 编号）
            for (size_t i = 0; i < boxNumberLabels.size(); ++i)
            {
                const std::string name = u8"编号标注 " + boxNumberLabels[i].text;
                viewer.DisplayText(boxNumberLabels[i].position,
                                   TCollection_AsciiString(boxNumberLabels[i].text.c_str()),
                                   Quantity_Color(Quantity_NOC_RED), 22.0, name.c_str());
            }
            // 同一 GroupID 的总 box：透明实体 + 绿色虚线边框，仅可见边框
            for (size_t i = 0; i < boxGroupShapes.size(); ++i)
            {
                const std::string name = u8"Group 总 Box #" + std::to_string(i + 1);
                viewer.DisplayShapeDashed(boxGroupShapes[i],
                                          Quantity_Color(Quantity_NOC_GREEN), 1.0, 2.0, name.c_str());
            }
            // Ground 地面线：红色线框，与 Box 平面交叉线同一颜色定义
            for (size_t i = 0; i < groundLines.size(); ++i)
            {
                const std::string name = u8"地面线 #" + std::to_string(i + 1);
                viewer.DisplayShape(groundLines[i],
                                    Quantity_Color(Quantity_NOC_RED), AIS_WireFrame, name.c_str());
            }
            // FaceInfo 面轮廓线：黄色线框，同样走默认图层，不干扰其它内容
            for (size_t i = 0; i < faceLines.size(); ++i)
            {
                const std::string name = u8"面轮廓线 #" + std::to_string(i + 1);
                viewer.DisplayShape(faceLines[i],
                                    Quantity_Color(Quantity_NOC_YELLOW), AIS_WireFrame, name.c_str());
            }
            viewer.FitAll();
            viewer.Run();
        }
    }

    // 多方向正交投影：视线方向 + 屏幕上方向作为参数，4 个视图在同一 DXF 中左右排开
    //std::vector<ProjectedPolyline2D> Curves;
   // OCCT_ProjectTest(gp_Dir(1,0,0), gp_Dir(0,0,1),   0, Curves);   // 右视（相机在 +X 侧）
    //OCCT_ProjectTest(gp_Dir(0,1,0), gp_Dir(0,0,1), 200, Curves);   // 前视（相机在 +Y 侧）
    //OCCT_ProjectTest(gp_Dir(0,0,1), gp_Dir(1,0,0), 400, Curves);   // 俯视（相机在 +Z 侧，屏幕上=world+X）
    //OCCT_ProjectTest(gp_Dir(1,1,1), gp_Dir(1,0,0), 600, Curves);   // 等轴测

    //OcclusionDemo();   // 遮挡消隐能力验证（结果不写入 DXF）

    // 将投影轮廓写入 DXF 文件
    //if (!WriteProjectedCurvesToDXF(Curves, "projection.dxf"))
    //{
	    //std::cout << "投影轮廓写入 DXF 失败！" << std::endl;
	   // return -1;
    //}

    //std::cout << "\n========== dxflib DLL 导入测试 ==========" << std::endl;
    //DXFLIB_Test();
    return 0;
}