import streamlit as st
import time
import random
import folium
from streamlit_folium import st_folium
import pandas as pd
import math
import json
from folium.plugins import Draw

# --- 坐标系转换函数 ---  
def wgs84_to_gcj02(lon, lat):
    """WGS-84 转 GCJ-02"""
    if out_of_china(lon, lat):
        return lon, lat
    dlat = transform_lat(lon - 105.0, lat - 35.0)
    dlon = transform_lon(lon - 105.0, lat - 35.0)
    radlat = lat / 180.0 * math.pi
    magic = math.sin(radlat)
    magic = 1 - 0.00669342162296594323 * magic * magic
    sqrtmagic = math.sqrt(magic)
    dlat = (dlat * 180.0) / ((6378245.0 * (1 - 0.00669342162296594323)) / (magic * sqrtmagic) * math.pi)
    dlon = (dlon * 180.0) / (6378245.0 / sqrtmagic * math.cos(radlat) * math.pi)
    mglat = lat + dlat
    mglon = lon + dlon
    return mglon, mglat


def gcj02_to_wgs84(lon, lat):
    """GCJ-02 转 WGS-84"""
    if out_of_china(lon, lat):
        return lon, lat
    dlat = transform_lat(lon - 105.0, lat - 35.0)
    dlon = transform_lon(lon - 105.0, lat - 35.0)
    radlat = lat / 180.0 * math.pi
    magic = math.sin(radlat)
    magic = 1 - 0.00669342162296594323 * magic * magic
    sqrtmagic = math.sqrt(magic)
    dlat = (dlat * 180.0) / ((6378245.0 * (1 - 0.00669342162296594323)) / (magic * sqrtmagic) * math.pi)
    dlon = (dlon * 180.0) / (6378245.0 / sqrtmagic * math.cos(radlat) * math.pi)
    mglat = lat + dlat
    mglon = lon + dlon
    return lon * 2 - mglon, lat * 2 - mglat


def transform_lat(lon, lat):
    ret = -100.0 + 2.0 * lon + 3.0 * lat + 0.2 * lat * lat + 0.1 * lon * lat + 0.2 * math.sqrt(abs(lon))
    ret += (20.0 * math.sin(6.0 * lon * math.pi) + 20.0 * math.sin(2.0 * lon * math.pi)) * 2.0 / 3.0
    ret += (20.0 * math.sin(lat * math.pi) + 40.0 * math.sin(lat / 3.0 * math.pi)) * 2.0 / 3.0
    ret += (160.0 * math.sin(lat / 12.0 * math.pi) + 320 * math.sin(lat * math.pi / 30.0)) * 2.0 / 3.0
    return ret


def transform_lon(lon, lat):
    ret = 300.0 + lon + 2.0 * lat + 0.1 * lon * lon + 0.1 * lon * lat + 0.1 * math.sqrt(abs(lon))
    ret += (20.0 * math.sin(6.0 * lon * math.pi) + 20.0 * math.sin(2.0 * lon * math.pi)) * 2.0 / 3.0
    ret += (20.0 * math.sin(lon * math.pi) + 40.0 * math.sin(lon / 3.0 * math.pi)) * 2.0 / 3.0
    ret += (150.0 * math.sin(lon / 12.0 * math.pi) + 300.0 * math.sin(lon / 30.0 * math.pi)) * 2.0 / 3.0
    return ret


def out_of_china(lon, lat):
    """判断是否在中国境外"""
    return not (73.66 < lon < 135.05 and 3.86 < lat < 53.55)


def point_in_polygon(point, polygon):
    """判断点是否在多边形内部（射线法）"""
    x, y = point
    n = len(polygon)
    inside = False
    
    for i in range(n):
        j = (i + 1) % n
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        
        if ((yi > y) != (yj > y)):
            x_intersect = (y - yi) * (xj - xi) / (yj - yi) + xi
            if x < x_intersect:
                inside = not inside
    
    return inside


def line_intersects_polygon(line_start, line_end, polygon):
    """判断线段是否与多边形相交或穿过多边形"""
    if point_in_polygon(line_start, polygon) or point_in_polygon(line_end, polygon):
        return True
    
    n = len(polygon)
    for i in range(n):
        j = (i + 1) % n
        poly_start = polygon[i]
        poly_end = polygon[j]
        
        if segments_intersect(line_start, line_end, poly_start, poly_end):
            return True
    
    return False


def segments_intersect(a1, a2, b1, b2):
    """判断两条线段是否相交"""
    def ccw(A, B, C):
        return (B[0]-A[0])*(C[1]-A[1]) - (B[1]-A[1])*(C[0]-A[0])
    
    A, B, C, D = a1, a2, b1, b2
    return (ccw(A,C,D)*ccw(B,C,D) < 0) and (ccw(A,B,C)*ccw(A,B,D) < 0)

# --- 1. 页面配置 ---
st.set_page_config(page_title="无人机智能监控系统", layout="wide")

# --- 2. 初始化数据 ---
if 'points' not in st.session_state:
    st.session_state.points = []  # 存储心跳包数据
if 'a_point' not in st.session_state:
    st.session_state.a_point = None  # A点坐标
if 'b_point' not in st.session_state:
    st.session_state.b_point = None  # B点坐标
if 'obstacles' not in st.session_state:
    st.session_state.obstacles = []  # 存储障碍物数据
if 'current_obstacle' not in st.session_state:
    st.session_state.current_obstacle = []  # 存储当前正在绘制的障碍物
if 'draw_result' not in st.session_state:
    st.session_state.draw_result = None  # 存储绘制结果
if 'route_generated' not in st.session_state:
    st.session_state.route_generated = False  # 标记是否已生成航线
if 'selected_route' not in st.session_state:
    st.session_state.selected_route = None  # 存储选择的航线方案
if 'obstacles_above' not in st.session_state:
    st.session_state.obstacles_above = []  # 存储高于飞行高度的障碍物

# --- 3. 侧边栏：页面选择 ---
st.sidebar.title("导航")
page = st.sidebar.radio("选择功能", ["航线规划", "飞行监控", "坐标系转换"])

# --- 4. 功能实现 ---
if page == "航线规划":
    st.title("📍 航线规划界面")

    # --- 坐标系选择 ---
    st.subheader("坐标系设置")
    coord_system = st.radio("输入坐标系", ["WGS-84", "GCJ-02 (高德/百度)"], index=1)
    st.info(f"当前选择坐标系：**{coord_system}**")

    # --- A点设置 ---
    st.subheader("起点 A")
    col1, col2 = st.columns(2)
    with col1:
        lat_a = st.number_input("纬度", value=32.2332, format="%.4f", key="lat_a")
    with col2:
        lon_a = st.number_input("经度", value=118.749, format="%.4f", key="lon_a")
    if st.button("设置 A 点"):
        # 根据选择的坐标系进行转换
        if coord_system == "GCJ-02 (高德/百度)":
            # 存储为WGS-84坐标
            lon_wgs84, lat_wgs84 = gcj02_to_wgs84(lon_a, lat_a)
            st.session_state.a_point = (lat_wgs84, lon_wgs84)
        else:
            st.session_state.a_point = (lat_a, lon_a)
        st.success("A 点设置成功！")

    # --- B点设置 ---
    st.subheader("终点 B")
    col1, col2 = st.columns(2)
    with col1:
        lat_b = st.number_input("纬度", value=32.2343, format="%.4f", key="lat_b")
    with col2:
        lon_b = st.number_input("经度", value=118.750, format="%.4f", key="lon_b")
    if st.button("设置 B 点"):
        # 根据选择的坐标系进行转换
        if coord_system == "GCJ-02 (高德/百度)":
            # 存储为WGS-84坐标
            lon_wgs84, lat_wgs84 = gcj02_to_wgs84(lon_b, lat_b)
            st.session_state.b_point = (lat_wgs84, lon_wgs84)
        else:
            st.session_state.b_point = (lat_b, lon_b)
        st.success("B 点设置成功！")

    # --- 无人机参数设置 ---
    st.subheader("✈️ 无人机参数设置")
    col1, col2 = st.columns(2)
    with col1:
        flight_height = st.number_input("飞行高度 (米)", min_value=0.1, value=15.0, step=0.5, key="flight_height")
    with col2:
        safety_radius = st.number_input("安全半径 (米)", min_value=1.0, value=5.0, step=0.5, key="safety_radius")
    
    # --- 障碍物管理 ---
    st.subheader("🚧 障碍物管理")
    
    # 障碍物高度设置
    obstacle_height = st.number_input("障碍物高度 (米)", min_value=0.1, value=10.0, step=0.5, key="obstacle_height")
    
    # 控制按钮
    col1, col2, col3, col4 = st.columns(4)
    with col1:
        if st.button("保存当前绘制为障碍物"):
            if st.session_state.draw_result and st.session_state.draw_result.get('geometry'):
                geometry = st.session_state.draw_result['geometry']
                if geometry['type'] == 'Polygon':
                    coordinates = geometry['coordinates'][0]
                    # 转换坐标格式为 (lat, lon)
                    polygon_points = [(coord[1], coord[0]) for coord in coordinates]
                    # 保存障碍物数据
                    obstacle = {
                        'points': polygon_points,
                        'height': obstacle_height
                    }
                    st.session_state.obstacles.append(obstacle)
                    st.success("障碍物保存成功！")
                else:
                    st.warning("请绘制多边形障碍物！")
            else:
                st.warning("请先在地图上绘制障碍物！")
    with col2:
        if st.button("清除所有障碍物"):
            st.session_state.obstacles = []
            st.success("所有障碍物已清除！")
    with col3:
        if st.button("导出障碍物为JSON"):
            if st.session_state.obstacles:
                # 转换障碍物数据为JSON
                obstacles_json = json.dumps(st.session_state.obstacles, indent=2)
                # 创建下载链接
                st.download_button(
                    label="下载JSON文件",
                    data=obstacles_json,
                    file_name="obstacles.json",
                    mime="application/json"
                )
            else:
                st.warning("没有障碍物可导出！")
    with col4:
        # 上传JSON文件
        uploaded_file = st.file_uploader("导入障碍物JSON", type="json")
        if uploaded_file:
            try:
                # 读取并解析JSON文件
                obstacles_data = json.load(uploaded_file)
                # 验证数据格式
                if isinstance(obstacles_data, list):
                    st.session_state.obstacles = obstacles_data
                    st.success("障碍物导入成功！")
                else:
                    st.error("JSON文件格式错误！")
            except Exception as e:
                st.error(f"导入失败：{str(e)}")
    
    # 显示已保存的障碍物
    if st.session_state.obstacles:
        st.write(f"已保存的障碍物数量: {len(st.session_state.obstacles)}")
        for i, obstacle in enumerate(st.session_state.obstacles):
            st.write(f"障碍物 {i+1}: 高度 {obstacle['height']} 米, 顶点数 {len(obstacle['points'])}")
    
    # --- 航线规划 ---
    st.subheader("🛣️ 航线规划")
    if st.session_state.a_point and st.session_state.b_point:
        col1, col2 = st.columns([1, 3])
        with col1:
            if st.button("生成航线"):
                # 检查是否有障碍物（高度足够或航线穿过多边形区域）
                obstacles_above = []
                obstacles_below = []
                
                for obstacle in st.session_state.obstacles:
                    is_obstacle = False
                    
                    if obstacle['height'] >= flight_height:
                        is_obstacle = True
                    else:
                        # 即使高度低于飞行高度，如果航线穿过多边形区域也视为障碍物
                        if line_intersects_polygon(st.session_state.a_point, st.session_state.b_point, obstacle['points']):
                            is_obstacle = True
                    
                    if is_obstacle:
                        obstacles_above.append(obstacle)
                    else:
                        obstacles_below.append(obstacle)
                
                st.session_state.obstacles_above = obstacles_above
                st.session_state.route_generated = True
                st.session_state.selected_route = None
        
        # 显示航线规划结果
        if st.session_state.route_generated:
            if not st.session_state.obstacles_above:
                st.success("没有高于飞行高度的障碍物，可直接飞行！")
            else:
                st.info(f"发现 {len(st.session_state.obstacles_above)} 个高于飞行高度的障碍物，需要绕行")
                
                # 生成航线选项
                route_options = ["直接飞跃（高度足够）", "向左绕行", "向右绕行", "最佳航线"]
                st.session_state.selected_route = st.radio(
                    "选择航线", 
                    route_options, 
                    index=route_options.index(st.session_state.selected_route) if st.session_state.selected_route in route_options else 3,
                    key="route_selection"
                )
                
                if st.session_state.selected_route == "直接飞跃（高度足够）":
                    st.warning("当前飞行高度低于障碍物高度，不建议直接飞跃！")
                elif st.session_state.selected_route == "最佳航线":
                    st.success("已选择最佳航线，系统会自动计算最优路径")
                else:
                    st.success(f"已选择{st.session_state.selected_route}方案")
    else:
        st.warning("请先设置 A 点和 B 点！")

    # --- 地图显示 ---
    st.subheader("地图显示")
    if st.session_state.a_point and st.session_state.b_point:
        # 创建卫星图地图（ArcGIS World Imagery）
        m = folium.Map(
            location=st.session_state.a_point,
            zoom_start=18,
            tiles='https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
            attr='ArcGIS World Imagery'
        )

        # 添加Draw插件
        draw = Draw(
            export=True,
            position='topleft',
            draw_options={
                'polyline': False,
                'rectangle': False,
                'circle': False,
                'circlemarker': False,
                'marker': False,
                'polygon': True
            }
        )
        draw.add_to(m)

        # 在地图上标记 A 点和 B 点
        folium.Marker(st.session_state.a_point, popup="起点 A", icon=folium.Icon(color="green")).add_to(m)
        folium.Marker(st.session_state.b_point, popup="终点 B", icon=folium.Icon(color="red")).add_to(m)

        # 画一条线连接 A 和 B
        folium.PolyLine([st.session_state.a_point, st.session_state.b_point], color="blue").add_to(m)

        # 显示已保存的障碍物
        for i, obstacle in enumerate(st.session_state.obstacles):
            # 显示障碍物多边形
            folium.Polygon(
                obstacle['points'],
                color="red",
                fill=True,
                fill_color="red",
                fill_opacity=0.3,
                popup=f"障碍物 {i+1} (高度: {obstacle['height']} 米)"
            ).add_to(m)

        # 在网页上显示地图
        output = st_folium(m, width=700, height=500, key="map")
        
        # 处理绘制结果
        if output and output.get('last_active_drawing'):
            st.session_state.draw_result = output['last_active_drawing']
    else:
        st.warning("请先设置 A 点和 B 点！")

elif page == "飞行监控":
    st.title("📡 飞行监控界面")

    # --- 模拟心跳包数据 ---
    st.subheader("实时心跳包数据")
    if st.button("开始发送心跳包"):
        for i in range(10):  # 模拟发送 10 个数据包
            time.sleep(1)  # 每隔 1 秒发送一次
            # 模拟数据：序号、时间、经纬度（这里用随机数模拟无人机位置变化）
            seq = i + 1
            timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
            lat = random.uniform(32.2330, 32.2350)  # 随机纬度
            lon = random.uniform(118.7480, 118.7510)  # 随机经度

            # 存储数据
            st.session_state.points.append({
                "序号": seq,
                "时间": timestamp,
                "纬度": lat,
                "经度": lon
            })

            # 在页面上显示最新一条数据
            st.write(f"序号: {seq}, 时间: {timestamp}, 位置: ({lat:.4f}, {lon:.4f})")

        st.success("心跳包发送完成！")

    # --- 显示历史数据 ---
    if st.session_state.points:
        st.subheader("历史数据表格")
        df = pd.DataFrame(st.session_state.points)
        st.dataframe(df)

        # --- 数据可视化 ---
        st.subheader("飞行轨迹图")
        # 如果有 A 点和 B 点，画地图
        if st.session_state.a_point and st.session_state.b_point:
            m = folium.Map(
                location=st.session_state.a_point,
                zoom_start=18,
                tiles='https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
                attr='ArcGIS World Imagery'
            )
            folium.Marker(st.session_state.a_point, popup="起点 A", icon=folium.Icon(color="green")).add_to(m)
            folium.Marker(st.session_state.b_point, popup="终点 B", icon=folium.Icon(color="red")).add_to(m)
            folium.PolyLine([st.session_state.a_point, st.session_state.b_point], color="blue").add_to(m)

            # 画出无人机飞行轨迹
            points = [(p["纬度"], p["经度"]) for p in st.session_state.points]
            if points:
                folium.PolyLine(points, color="orange", weight=2.5, opacity=1).add_to(m)

            # 显示已保存的障碍物
            for i, obstacle in enumerate(st.session_state.obstacles):
                # 显示障碍物多边形
                folium.Polygon(
                    obstacle['points'],
                    color="red",
                    fill=True,
                    fill_color="red",
                    fill_opacity=0.3,
                    popup=f"障碍物 {i+1} (高度: {obstacle['height']} 米)"
                ).add_to(m)

            st_folium(m, width=700, height=500)
        else:
            st.warning("请先在“航线规划”页面设置 A 点和 B 点！")

elif page == "坐标系转换":
    st.title("🌍 坐标系转换工具")
    
    # 转换方向选择
    conversion_type = st.radio("转换方向", ["WGS-84 → GCJ-02", "GCJ-02 → WGS-84"])
    
    # 输入坐标
    st.subheader("输入坐标")
    col1, col2 = st.columns(2)
    with col1:
        input_lat = st.number_input("纬度", value=32.2332, format="%.6f")
    with col2:
        input_lon = st.number_input("经度", value=118.7490, format="%.6f")
    
    # 执行转换
    if st.button("执行转换"):
        if conversion_type == "WGS-84 → GCJ-02":
            output_lon, output_lat = wgs84_to_gcj02(input_lon, input_lat)
            st.success(f"转换结果：GCJ-02 坐标 ({output_lat:.6f}, {output_lon:.6f})")
        else:
            output_lon, output_lat = gcj02_to_wgs84(input_lon, input_lat)
            st.success(f"转换结果：WGS-84 坐标 ({output_lat:.6f}, {output_lon:.6f})")
    
    # 显示转换说明
    st.info("WGS-84 是国际标准坐标系，GCJ-02 是中国国测局坐标系（高德/百度地图使用）")