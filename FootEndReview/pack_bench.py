"""Build or independently verify the offline functional-foot R29 single-leg prototype kit."""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import hashlib
import io
import json
import os
from pathlib import Path, PurePosixPath
import posixpath
import re
import tempfile
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree as ET
import zipfile

ROOT = Path(__file__).resolve().parents[1]
REVIEW = ROOT / "FootEndReview"
OE = REVIEW / "original"
R29 = REVIEW / "r29"
DOCK = ROOT / "solidworks/MagneticDock"
PROOF = DOCK / "Loads/Qualification/BroadFit/RT28AU/Proof"
BOM = "FootEndReview/r29_bom.csv"
BOM_SOURCE = "模型或依据（仓库根目录起）"
INDEX = "足头分件索引.csv"
MANIFEST = "文件及SHA256.csv"
START = "从这里开始.md"
KIT = "R29_功能足单足打样包.zip"
LINK = re.compile(r"\[([^\]]*)\]\(([^)]+)\)")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def filekey(path):
    return path.resolve().relative_to(ROOT).as_posix()


def stream_hash(stream):
    digest = hashlib.sha256()
    for block in iter(lambda: stream.read(1024*1024), b""):
        digest.update(block)
    return digest.hexdigest()


def file_hash(path):
    with path.open("rb") as stream:
        return stream_hash(stream)


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def csv_bytes(records):
    buffer = io.StringIO(newline="")
    writer = csv.DictWriter(buffer, fieldnames=records[0])
    writer.writeheader()
    writer.writerows(records)
    return buffer.getvalue().encode("utf-8-sig")


def read_json(path):
    return json.loads(path.read_bytes())


def valid_key(key):
    p = PurePosixPath(key)
    return not p.is_absolute() and key == p.as_posix() and ".." not in p.parts and "\\" not in key and ":" not in key


def active(group, drive, locked_drive):
    # Same groups and angles as MagneticDock/Geometry/check_stroke.py::active.
    if group == "spring_rest":
        return drive >= 0
    if group == "spring_out":
        return drive == -45
    if group in ("detent_rest", "detent_flex"):
        return (drive in (0, locked_drive)) == (group == "detent_rest")
    return True


def head_sources():
    # Resolve the original/oe_foot.py::inventory sources without requiring a CAD kernel.
    # The accepted assembly's actual neutral component list is the identity check below.
    overrides = read_json(PROOF / "Loads/cad_inputs.json")
    drive = (DOCK / overrides["motor_carrier"]["path"]).parents[1] / "drive.csv"
    sources = {}
    for manifest in (DOCK / "Geometry/geometry.csv", drive, DOCK / "Electronics/electronics.csv"):
        for row in rows(manifest):
            part = row["part"]
            if part.startswith(("pitch_bus", "stator_", "body_")):
                continue
            sources[part] = (manifest.parent/"Parts"/(part+".step"), row["group"], row["material_basis"])
    known = {r["part"] for r in rows(PROOF/"package_occupancy.csv")
             if float(r["zmin_pitch_mm"]) > 34.8 and r["group"] != "datum"}
    latest_material = {r["part"]:r["material_basis"] for r in rows(PROOF/"Loads/candidate_geometry.csv")}
    sources = {p:(path, group, latest_material.get(p, material)) for p,(path,group,material) in sources.items()
               if p in known or group in ("detent_flex","spring_out")}
    for part, revision in overrides.items():
        if part in sources:
            path = DOCK / revision["path"]
            require(file_hash(path) == revision["sha256"], f"AU 基准摘要不符 {part}")
            sources[part] = (path, *sources[part][1:])
    summary = read_json(OE/"summary.json")
    spine = OE/"oe_head_spine.step"
    require(file_hash(spine)==summary["head_spine_sha256"], "生产背壳摘要不符")
    sources["back_body"] = (spine, sources["back_body"][1], "Ti-6Al-4V")
    states = read_json(PROOF/"SeatedPair/full_head_check.json")["states"]
    locked_drive = next(s["drive_deg"] for s in states if s["state"]=="Locked")
    states_for = {name:[s["state"] for s in states if active(group, s["drive_deg"], locked_drive)]
                  for name,(_,group,_) in sources.items()}
    neutral = [p for p,ss in states_for.items() if states[0]["state"] in ss]
    require(neutral == summary["part_count"] and len(neutral)==summary["stowed_solids"]==55,
            "分件库存与实际收回态实体列表不一致")
    require(len(states)==9 and all(sum(s["state"] in ss for ss in states_for.values())==55 for s in states),
            "动作态实体数不符")
    return sources, states_for


def bom_part_ids(row):
    for token in row["CAD标识"].split(" / "):
        if " … " in token:
            lo,hi = token.split(" … ")
            if lo.startswith("magnet_"):
                yield from (f"magnet_{i}_{'N' if i%2 else 'S'}" for i in range(1,7))
            else:
                prefix=lo.rsplit("_",1)[0]
                yield from (f"{prefix}_{i}" for i in range(1,int(hi)+1))
        elif row["CAD标识"].startswith("controller_substrate") and not token.startswith("controller_"):
            yield "controller_"+token
        else:
            yield token


def model_usage(part, category):
    if part in ("detent_leaf_flex","return_spring_ejected"):
        return "同一簧片或弹簧的变形姿态；数量计入收回态"
    if "weld" in part:
        return "焊缝工艺区域；随焊接工序验收"
    if part.startswith("magnet_"):
        return "采购磁体的安装位置与极性"
    if part in ("motor_0308_03B_envelope","motor_output_shaft","controller_motor_flex"):
        return "采购电机总成所含零件或空间包络"
    if category=="足头电子订制" and part not in ("controller_insulator","controller_flex_clamp"):
        return "PCBA 器件包络、基板或粘接层，按对应 BOM 套件订制"
    return "成品机械零件，依 STEP、材料与 BOM 工艺制作"


def add_head(entries, bom):
    sources, states = head_sources()
    mapped = {part:r for r in bom if r["CAD标识"] for part in bom_part_ids(r)}
    index = []
    for name,(source,group,material) in sources.items():
        base = {"detent_leaf_flex":"detent_leaf_seated","return_spring_ejected":"return_spring_rest"}.get(name,name)
        require(base in mapped, "缺单台 BOM 对照 "+name)
        row = mapped[base]
        key = filekey(source) if name=="back_body" else f"足头逐件STEP/{name}.step"
        entries[key] = source
        index.append({"CAD标识":name,"包内STEP":key,"对应单台BOM品名":row["品名"],"材料或包络依据":material,
                      "制造与采购用途":model_usage(name,row["分类"]),"实体所在状态":" / ".join(states[name]),
                      "同一实物主标识":base,"运动组":group,"源库路径（追溯）":filekey(source),"源STEP_SHA256":file_hash(source)})
    require(len(index)==57 and all(r["实体所在状态"] for r in index), "缺少足头动作态输入")
    entries[INDEX] = csv_bytes(index)


def offline_docs(entries):
    # Keep all original R29_N20 files byte-for-byte. Some historical R29 documentation
    # was copied from mechanical_design/ with sibling references. Supply those pages
    # at the referenced paths, then retain only offline links in the auxiliary copies.
    for key, source in list(entries.items()):
        if not key.startswith("R29_N20/") or not key.endswith(".md"):
            continue
        original=source.read_text(encoding="utf-8-sig")
        for href in (m[2] for m in LINK.finditer(original)):
            url = urlsplit(href)
            if url.scheme or not url.path:
                continue
            target = posixpath.normpath(posixpath.join(posixpath.dirname(key),unquote(url.path)))
            if target==KIT:
                # The repository README links to the ZIP itself. Inside that ZIP
                # link to its guide, and retain the byte-identical original as text.
                entries[key+".仓库原文.txt"]=source
                offline=entries[key].decode("utf-8") if isinstance(entries[key],bytes) else original
                guide=posixpath.relpath(START,posixpath.dirname(key))
                entries[key]=offline.replace("]("+href+")","]("+guide+")").encode("utf-8")
                continue
            if target not in entries:
                sibling = ROOT/"swarm-bots/docs/mechanical_design"/unquote(url.path)
                require(valid_key(target) and sibling.is_file(), f"原 R29 离线链接缺失 {key} -> {target}")
                entries[target] = sibling
    by_source={v.resolve():k for k,v in entries.items() if isinstance(v,Path)}
    for key, source in list(entries.items()):
        if not key.endswith(".md") or not isinstance(source,Path):
            continue
        if key.startswith("R29_N20/") and source == ROOT/key:
            continue
        def link(m):
            label, href = m[1], m[2]
            url = urlsplit(href)
            if url.scheme or not url.path:
                return m[0]
            normalized = posixpath.normpath(posixpath.join(posixpath.dirname(key),unquote(url.path)))
            if normalized in entries or any(k.startswith(normalized+"/") for k in entries):
                return m[0]
            # Keep manufacturing and electrical supplementary data that are small, direct references.
            target = (source.parent/unquote(url.path)).resolve()
            if target in by_source:
                destination=posixpath.relpath(by_source[target],posixpath.dirname(key) or ".")
                return f"[{label}]({destination}" + (f"#{url.fragment}" if url.fragment else "") + ")"
            if valid_key(normalized) and target.is_relative_to(ROOT) and target.is_file() and target.suffix.lower() in (
                    ".csv",".json",".pdf",".py",".png",".jpg") and target.stat().st_size < 4_000_000:
                entries[normalized]=target
                return m[0]
            return f"{label}（完整仓库扩展资料）"
        content=source.read_text(encoding="utf-8-sig")
        adjusted=LINK.sub(link,content)
        if adjusted != content:
            entries[key]=adjusted.encode("utf-8")


START_TEXT = """# R29 功能足单足打样包

本包的单台 BOM 适用于一条腿。另附[放宽机架的四腿基准足总装](FootEndReview/chassis/four_leg_datum_corrected.step)与[四腿修订说明](FootEndReview/chassis/README.md)。该总装沿用基准足及原四面机架，每腿只保留一枚主动侧舵盘中心螺钉。

先按[校正版基准足单台 STEP](FootEndReview/r29/bench_datum_corrected.step)装配、对零和标定两轴，再按[功能足单台 STEP](FootEndReview/r29/bench_oe_head.step)换装转接叉、成品销和锁头。两份总装均以 mm 为单位。安装 Pitch 正侧舵盘前，先取下主动侧原厂中心螺钉 2-5_4，实测螺距、有效啮合与孔底余量，再装 **一枚 M2.5 × 6 中心螺钉**。主动侧只装一枚，反侧保留原有螺钉。归档的 R29_N20/bench_N20.step 用于原版来源追溯。

Yaw 采用 Waveshare DCGM-N20-12V-EN-200RPM 编码电机，Pitch 采用 CF12-6 舵机。按 [单台 XLSX](FootEndReview/r29_bom.xlsx) 或 [CSV](FootEndReview/r29_bom.csv) 备料，同一列从头计到尾。R29_N20 目录保留原四足资料，其数量用于四足构型。两份零位总装审查各检出九组正体积，其中七组来自供应商零件内部，一组为舵盘花键，一组为中心螺纹配合。首件按表量配花键和螺纹。[全体配对报告](FootEndReview/r29/assembly_contacts.md) · [各组实体及处置明细](FootEndReview/r29/assembly_contacts.csv)

1. 按[控制板方案和接线](FootEndReview/bench_compatibility.md)在点动观测与位置闭环中选一套。Pitch 用现成 Waveshare ESP32 舵机驱动板。Yaw 点动版用 Jrk 加 Pico 读取 AB 计数；闭环版用 RoboClaw 2x7A 接电机和编码器。实物先确定零位、方向、每圈计数与限流。
2. 底架、电机垫片和编码器接线尺寸见[R29 基础资料](R29_N20/打样说明.md)。基准足使用上方校正版装配；功能足的替换件、装配顺序与软件行程见[功能足打样说明](FootEndReview/r29/README.md)。试配用[专用叉 STL](FootEndReview/r29/r29_oe_fork.stl)、[一体背壳 STL](FootEndReview/original/oe_head_spine.stl)及[定位销 STL](FootEndReview/original/oe_production_pin.stl)。R29_N20/通用试装STL 及 face_spacer.stl 内有原台架网格。承载件按 BOM 指定工艺制作，止退用金属销和采购件。
3. [足头分件索引](足头分件索引.csv)给出每一实体的包内 STEP、材料、BOM 品名、用途、替换状态及上游几何摘要。收回态 55 个实体，9 个状态合计使用 57 种表示。簧片和回位弹簧各占两个状态模型，同一只实物按 BOM 备一件。焊接区域按工序核算；电机轴、软排与电机本体按一套；板上器件按 PCBA 核算。
4. 足端主动锁紧还需要独立三相驱动及供电。包内的[足端器件与板形](solidworks/MagneticDock/Electronics/README.md)用于询价与装配设计；原理图、布线和启动换相尚需实测。首轮可独立支承足头，以基准足先测两轴，再用适配足做机械试配。受载范围以功能足说明的计算工况及实测记录为准。

[文件及 SHA-256 清单](文件及SHA256.csv)列出除自身外的全部文件。清单内的路径以本页所在目录为根。单台 BOM 的“模型或依据”路径同样从此目录起算；源库路径仅用于追溯。构建时会重新读取归档，逐项校验字节数、CRC 与 SHA-256。解包后也可用 Python 3.9 或更新版运行 `python FootEndReview/pack_bench.py --verify "原始ZIP的路径"` 重新验证。
"""


def geometry_files(geometry):
    return {**geometry["source_sha256"],
            "FootEndReview/r29/r29_oe_fork.step":geometry["manufactured_step_sha256"],
            "FootEndReview/r29/r29_oe_fork.stl":geometry["stl_sha256"],
            "FootEndReview/r29/bench_oe_head.step":geometry["assembly_sha256"],
            "FootEndReview/r29/bench_datum_corrected.step":geometry["corrected_datum_step_sha256"]}


def collect():
    entries = {}
    for folder in (ROOT/"R29_N20",R29):
        for p in sorted(folder.rglob("*")):
            if p.is_file() and "__pycache__" not in p.parts and p.suffix != ".pyc":
                entries[filekey(p)] = p
    required = [ROOT/BOM, REVIEW/"r29_bom.xlsx", REVIEW/"bench_compatibility.md", REVIEW/"pack_bench.py",
                REVIEW/"chassis/four_leg_datum_corrected.step", REVIEW/"chassis/README.md",
                R29/"README.md",R29/"fit.json",R29/"geometry.json",R29/"r29_oe_fork.stl",R29/"bench_oe_head.step",
                R29/"bench_datum_corrected.step",R29/"assembly_contacts.csv",R29/"assembly_contacts.md",
                R29/"assembly_contacts.json",
                R29/"fold_witness.csv",R29/"fold_witness.json",R29/"endrange_cells.csv",R29/"endrange.json",R29/"head_travel.csv",
                R29/"pitch_clearance.csv",R29/"moving_parts_mass.csv",R29/"fork_strength.csv",
                *(OE/name for name in ("oe_foot.step","oe_head_spine.step","oe_head_spine.stl","oe_retained_pins.step",
                                      "oe_production_pin.stl","retained_pins.json","summary.json")),
                PROOF/"Loads/head_mass.csv",PROOF/"Loads/candidate_geometry.csv",PROOF/"SeatedPair/full_head_check.json",
                OE/"new_material_pair_check.csv",OE/"ground.json",OE/"strength/README.md",
                DOCK/"Electronics/electronics.csv"]
    bom=rows(ROOT/BOM)
    required.extend(ROOT/r[BOM_SOURCE].replace("\\","/") for r in bom)
    for p in required:
        require(p.is_file(), f"待生成/缺少交付输入 {p}")
        entries[filekey(p)]=p
    geometry=read_json(R29/"geometry.json")
    evidence=read_json(R29/"fit.json")
    for name,digest in geometry_files(geometry).items():
        p=ROOT/name.replace("\\","/")
        require(file_hash(p)==digest,"台架验证引用的模型已变动 "+name)
    require(evidence["adapter_sha256"]==geometry["manufactured_step_sha256"] and evidence["stl"]["watertight"],
            "适配叉验证与归档版本不一致")
    require(all(not c["overlaps"] for c in evidence["checks"].values()), "功能足台架存在未解决的干涉")
    add_head(entries,bom)
    offline_docs(entries)
    entries[START]=START_TEXT.encode("utf-8")
    return entries


def check_workbook(workbook_bytes, records):
    # Match the actual single-bench table, including blank cells and quantity columns.
    with zipfile.ZipFile(io.BytesIO(workbook_bytes)) as wb:
        require(wb.testzip() is None, "XLSX CRC 异常")
        ref=ET.fromstring(wb.read("xl/tables/table1.xml")).attrib["ref"]
        span=re.fullmatch(r"([A-Z])(\d+):([A-Z])(\d+)",ref)
        require(span is not None, "无法定位 XLSX 单台表头")
        a,first,b,last=span.groups()
        require(int(last)-int(first)==len(records) and ord(b)-ord(a)+1==len(records[0]),"XLSX/CSV 的行列数不同")
        xml=ET.fromstring(wb.read("xl/worksheets/sheet1.xml"))
        strings=[]
        if "xl/sharedStrings.xml" in wb.namelist():
            strings=["".join(s.itertext()) for s in ET.fromstring(wb.read("xl/sharedStrings.xml"))]
        cells={}
        for c in xml.findall(".//{*}c"):
            value=c.findtext("{*}v","")
            if c.get("t")=="s":
                value=strings[int(value)]
            elif c.get("t")=="inlineStr":
                value="".join(c.find("{*}is").itertext())
            cells[c.get("r")]=value
        expected=[list(records[0]),*(list(row.values()) for row in records)]
        for rowno,row in enumerate(expected,int(first)):
            for colno,value in enumerate(row,ord(a)):
                address=chr(colno)+str(rowno)
                require(cells.get(address,"")==value,"XLSX 与单台 CSV 不同 "+address)


def check_assembly_contacts(report, contacts, geometry, hashes):
    models={"functional_165":("bench_oe_head.step",geometry["assembly_solids"]),
            "datum_108":("bench_datum_corrected.step",geometry["corrected_datum_solids"])}
    for tag,(model,count) in models.items():
        case=report["models"][tag]
        require(PurePosixPath(case["file"].replace("\\","/")).name==model and
                case["sha256"]==hashes["FootEndReview/r29/"+model],"配对报告模型版本不符 "+tag)
        require(case["solids"]==count and case["total_pairs"]==count*(count-1)//2 and
                case["unresolved_pairs"]==0, "全体配对存在未复核项目 "+tag)
        rows_for_model=[r for r in contacts if r["assembly"]==tag]
        require(len(rows_for_model)==case["positive_pairs"],"配对明细数量不符 "+tag)
        require(Counter(r["classification"] for r in rows_for_model)==case["classification_counts"],
                "配对分类与汇总不符 "+tag)
        for row in rows_for_model:
            require(row["classification"] and row["manufacturing_action"],"实体接触记录缺少处置 "+tag)


def check_zip(path):
    with zipfile.ZipFile(path) as package:
        require(package.testzip() is None,"ZIP CRC 检查失败")
        names=package.namelist()
        require(len(set(k.casefold() for k in names))==len(names) and all(valid_key(k) for k in names),"包内路径错误")
        def table(key):
            return list(csv.DictReader(io.StringIO(package.read(key).decode("utf-8-sig"))))
        files=table(MANIFEST)
        require(len(files)==len(names)-1 and {r["包内路径"] for r in files}==set(names)-{MANIFEST},"包内清单未覆盖所有文件")
        for rec in files:
            key=rec["包内路径"]
            with package.open(key) as f:
                require(stream_hash(f)==rec["SHA256"] and package.getinfo(key).file_size==int(rec["字节"]),"摘要不符 "+key)
        hashes={r["包内路径"]:r["SHA256"] for r in files}
        reference=json.loads(package.read("FootEndReview/r29/geometry.json"))
        for key, digest in geometry_files(reference).items():
            require(hashes.get(key.replace("\\","/"))==digest,"归档几何与验证输入不符 "+key)
        check_assembly_contacts(json.loads(package.read("FootEndReview/r29/assembly_contacts.json")),
                                table("FootEndReview/r29/assembly_contacts.csv"),reference,hashes)
        strength=table("FootEndReview/r29/fork_strength.csv")
        require(strength and all(r["source_sha256"]==reference["manufactured_step_sha256"] for r in strength),
                "强度数据与适配叉不符")
        bill=table(BOM)
        for rec in bill:
            require(rec[BOM_SOURCE].replace("\\","/") in names,"BOM 指向包外 "+rec[BOM_SOURCE])
        index=table(INDEX)
        require(len(index)==57 and len({r["CAD标识"] for r in index})==57,"足头分件索引有误")
        for rec in index:
            require(hashes.get(rec["包内STEP"])==rec["源STEP_SHA256"],"足头分件来源与归档不符 "+rec["包内STEP"])
        for key in (k for k in names if k.endswith(".md")):
            for _,href in LINK.findall(package.read(key).decode("utf-8-sig")):
                url=urlsplit(href)
                if not url.scheme and url.path:
                    link=posixpath.normpath(posixpath.join(posixpath.dirname(key),unquote(url.path)))
                    require(link in names or any(n.startswith(link+"/") for n in names), f"离线链接失效 {key} -> {link}")
        check_workbook(package.read("FootEndReview/r29_bom.xlsx"),bill)
        return len(names)


def build(destination):
    entries=collect()
    destination=destination.resolve()
    destination.parent.mkdir(parents=True,exist_ok=True)
    temporary=tempfile.NamedTemporaryFile(dir=destination.parent,prefix=".r29-foot-",suffix=".zip",delete=False)
    temporary.close()
    temp=Path(temporary.name)
    try:
        with zipfile.ZipFile(temp,"w",zipfile.ZIP_DEFLATED,compresslevel=5) as z:
            manifest=[]
            for key,source in sorted(entries.items()):
                require(valid_key(key),f"不合法的包路径 {key}")
                with z.open(key,"w") as out:
                    digest=hashlib.sha256()
                    size=0
                    stream=source.open("rb") if isinstance(source,Path) else io.BytesIO(source)
                    with stream:
                        for block in iter(lambda:stream.read(1024*1024),b""):
                            out.write(block)
                            digest.update(block)
                            size+=len(block)
                manifest.append({"包内路径":key,"字节":size,"SHA256":digest.hexdigest()})
            with z.open(MANIFEST,"w") as out:
                out.write(csv_bytes(manifest))
        count=check_zip(temp)
        os.replace(temp,destination)
        return count
    finally:
        temp.unlink(missing_ok=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    choices=parser.add_mutually_exclusive_group()
    choices.add_argument("--output",type=Path,default=ROOT/KIT,help="输出 ZIP 路径")
    choices.add_argument("--verify",type=Path,help="只核对现有 ZIP，可离线执行")
    args=parser.parse_args()
    target=args.verify or args.output
    count=check_zip(target) if args.verify else build(target)
    print(f"{target}: {count} files, SHA256 {file_hash(target)}")
