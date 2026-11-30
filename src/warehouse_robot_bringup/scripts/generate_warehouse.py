import xml.etree.ElementTree as ET
from pathlib import Path

root = Path(__file__).resolve().parent.parent

source = root / "worlds" / "lidar_test.sdf"
target = root / "worlds" / "warehouse.sdf"

# 自动去除 XML 文件开头的空白字符和 BOM
content = source.read_text(encoding="utf-8-sig").lstrip()

tree = ET.ElementTree(ET.fromstring(content))
world = tree.getroot().find("world")

assert world is not None

# 删除原来的测试墙壁
for model in world.findall("model"):
    if model.get("name") == "wall":
        world.remove(model)


# 创建长方体障碍物
def add_box(name, x, y, sx, sy, sz, color):

    model = ET.SubElement(world, "model", name=name)

    ET.SubElement(model, "static").text = "true"

    ET.SubElement(model, "pose").text = (
        f"{x} {y} {sz / 2} 0 0 0"
    )

    link = ET.SubElement(model, "link", name="link")

    # 碰撞模型
    collision = ET.SubElement(
        link, "collision", name="collision"
    )

    geometry = ET.SubElement(collision, "geometry")
    box = ET.SubElement(geometry, "box")

    ET.SubElement(box, "size").text = f"{sx} {sy} {sz}"

    # 可视化模型
    visual = ET.SubElement(link, "visual", name="visual")

    geometry = ET.SubElement(visual, "geometry")
    box = ET.SubElement(geometry, "box")

    ET.SubElement(box, "size").text = f"{sx} {sy} {sz}"

    material = ET.SubElement(visual, "material")

    ET.SubElement(material, "ambient").text = color
    ET.SubElement(material, "diffuse").text = color


wall_color = "0.65 0.68 0.72 1"
shelf_color = "0.65 0.40 0.18 1"

# 四面围墙
add_box("wall_north", 0, 4, 10, 0.15, 1.5, wall_color)
add_box("wall_south", 0, -4, 10, 0.15, 1.5, wall_color)
add_box("wall_east", 5, 0, 0.15, 8, 1.5, wall_color)
add_box("wall_west", -5, 0, 0.15, 8, 1.5, wall_color)

# 四个货架
add_box("shelf_A1", -2.4, 1.5, 2.4, 0.65, 1.2, shelf_color)
add_box("shelf_A2", 2.4, 1.5, 2.4, 0.65, 1.2, shelf_color)
add_box("shelf_B1", -2.4, -1.5, 2.4, 0.65, 1.2, shelf_color)
add_box("shelf_B2", 2.4, -1.5, 2.4, 0.65, 1.2, shelf_color)

# 保存仓库场景
ET.indent(tree, space="    ")

tree.write(
    target,
    encoding="utf-8",
    xml_declaration=True
)

print(f"Warehouse created: {target.resolve()}")
print("4 walls + 4 shelves")