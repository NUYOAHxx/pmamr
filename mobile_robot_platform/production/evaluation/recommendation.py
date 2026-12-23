"""Printable offline recommendations derived from the integrity-checked ranking."""
from collections import Counter
from html import escape
from vehicle_core.course import write_text
from evaluation.selection import LABELS


def generate(root,rows,summary):
    sections = []
    def group(title):
        lines = []
        sections.append((title,lines))
        return lines

    modes = sorted({r.get('screen_mode','未记录') for r in rows})
    overview = group('测试范围')
    overview.append(f"{len(rows)} 项，预筛模式 {' / '.join(modes)}。尺寸为车体长 × 宽 × 高，单位 mm。")
    overview.append('二维地图无法判定上方净空。USD AABB 按含载荷高度保守投影，保留原图占用。预筛不能替代逐步碰撞和停靠验收。')
    if summary['partial']:
        overview.append('本次为局部重试，不参与全场推荐。')
    verified = group('实测优选 · 每种载荷按最小净距、换向次数、用时、误差排序')
    for load,rank in summary['ranking'].items():
        r = rank[0]
        verified.append(f"{load} / {r['variant']}，{r['runs']} 趟，最小净距 {r['min_mm']:.2f} mm，"
                        f"共换向 {r['reversals']} 次，平均 {r['mean_s']:.2f} s，"
                        f"最差 {r['worst_mm']:.3f} mm / {r['worst_deg']:.3f}°。")
    for title,key in [('全场最大可选底面积','maxima'),('分工位最大可选底面积','station_maxima')]:
        lines = group(title+' · 同一组合，禁止拼接不同车型的极值')
        for item in summary[key]:
            basis = '实测通过' if item['basis']=='verified' else '仅预筛'
            dims = ' × '.join(f'{n:g}' for n in item['dimensions_mm'])
            lines.append(f"{item.get('target','全场')} / {item['load']} / {basis} / {item['variant']} / {dims}")
    bounds = group('各工位最高候选 · 含载荷，仅限已扫描组合')
    best = {}
    from evaluation.selection import complete,qualified
    from collections import defaultdict
    stations = defaultdict(lambda:defaultdict(list))
    for row in rows:
        stations[row.get('target','all')][row['variant']].append(row)
    if not summary['partial']:
        for target,variants in stations.items():
            for variant,items in complete(variants).items():
                r = items[0]
                if r.get('screen_mode')=='USD AABB' and qualified(items):
                    key = (target,r['model'],r.get('load_profile','empty'),qualified(items))
                    best[key] = max(best.get(key,(0,'')),(r['envelope_height_mm'],variant))
    for key,(h,v) in sorted(best.items()):
        bounds.append(f"{' / '.join(key)} / {h:g} mm / {v}")
    failures = group('按工位检查失败与缺证')
    counts = Counter((r.get('target','全场'),r['failure_label'] or r['status']) for r in rows
                     if r['status'] not in ('passed','screened'))
    failures.extend(f'{t} / {reason} × {n}' for (t,reason),n in counts.items())
    md = ['# MRP 车型选型报告']
    html = ['<!doctype html><meta charset=utf-8><title>MRP 车型选型报告</title>',
            '<style>body{max-width:960px;margin:auto;font:16px/1.6 system-ui;color:#17344e}h2{border-top:2px solid #458;padding-top:12px}li{break-inside:avoid;overflow-wrap:anywhere}</style>',
            '<h1>MRP 车型选型报告</h1><a href="results.html">查看逐趟结果、净距和轨迹</a>']
    calc = ('计数口径：组合 = 底盘类型 × 载荷 × 尺寸档（长×宽×高网格）× 工位，'
            '逐行计数；"全部工位可用"= 候选尺寸在每一个工位的预筛/实测中都未越界；'
            '"逐工位最大底面积"= 每个工位按同一完整组合取长×宽面积最大的记录，'
            '不是把不同组合的长、宽拼接成一台车。')
    md.insert(1, f'- {calc}')
    html.insert(4, f'<p>{escape(calc)}</p>')
    for title,lines in sections:
        md.extend(['','## '+title,''])
        html.append('<h2>'+escape(title)+'</h2><ul>')
        for line in lines or ['暂无符合条件的记录。']:
            md.append('- '+escape(line))
            html.append('<li>'+escape(line)+'</li>')
        html.append('</ul>')
    write_text(root/'recommendation.md','\n'.join(md)+'\n')
    write_text(root/'recommendation.html',''.join(html))
