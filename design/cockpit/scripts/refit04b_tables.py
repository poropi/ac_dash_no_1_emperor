"""04b の測定 JSON を報告の2表に組み直す。既存の報告本文は書き換えない。"""
def value(v):
    return '—' if v is None else f'{v:.3f}'


def steering_tables(data):
    rows = data['steering']['table']
    a = ['| 舵角 | 腿・膝・腹 | その他の体 | 手袋 | 前腕 | 上腕 | 交差組数 |',
         '|---:|---:|---:|---:|---:|---:|---:|']
    b = ['| 舵角 | 不足 左/右 | 風防 | ケージ | 計器盤 | 内張り | 腿・膝・腹 | 左右の腕同士 | 実交差 |',
         '|---:|---:|---:|---:|---:|---:|---:|---:|---|']
    for row in rows:
        wheel = row['wheel']
        label = f"{row['degrees']:+d}°"
        gap = [value(wheel.get(k)) for k in ('腿・膝・腹','その他の固定部位','手袋','前腕','上腕')]
        hits = row['wheel_crossings']
        a.append('| ' + ' | '.join([label,*gap,str(len(hits)) if hits is not None else '—']) + ' |')
        deficit = row['reach_deficit_mm']
        arms = row['arms']
        cells = [(' / '.join(value(arms[p][k]) for p in ('手袋','前腕','上腕')) if arms else '—')
                 for k in ('風防','ケージ','計器盤','内張り','腿・膝・腹')]
        hits = []
        if arms:
            for region,n in row['arms_core_crossings'].items():
                if n:
                    hits.append(region+'×腿・膝・腹')
            if row['opposite_arm_crossings']:
                hits.append('左腕・手袋×右腕・手袋')
            for cross in (row['body_fixed_cockpit_contacts'] + row['arm_exterior_contacts'] + row['wheel_crossings']):
                hits.append(cross['from'].removeprefix('DRIVER:')+'×'+cross['part'].replace(' | ','・'))
        detail = '、'.join(dict.fromkeys(hits)) or ('0組' if arms else '—')
        b.append('| ' + ' | '.join([label,f"{deficit['L']:.1f} / {deficit['R']:.1f}",*cells,
                                   value(row['opposite_arms_mm']),detail]) + ' |')
    return ('### ハンドルと体の距離\n\n単位は mm。「その他の体」には頭・靴・胸を含み、両手が届かない角度では肩の回旋で変形する胸の一部を除いた。'
            '「—」は両手で握る姿勢を作れず、値を定義できない箇所。\n\n' +
            '\n'.join(a) + '\n\n### 操舵に追従した腕の距離\n\n'
            '単位は mm。各対象との距離は **手袋 / 前腕 / 上腕** の順で示す。'
            '左/右の不足は手首の目標が物理的な到達限界を何 mm 超えたかを表す。'
            'すべて左右の実メッシュを評価し、部位ごとに近い側を記録した。'
            '「実交差」は三角形の重なりを検出した組み合わせで、距離不足だけの角度とは区別した。\n\n' +
            '\n'.join(b) + '\n\n'
            '2°刻みの補足検査は中立から左右90°までを対象にした。'
            '±270°の行はその姿勢を単独で解いた結果であり、その前に到達不能な角度や交差のある角度があれば、'
            '実際にその舵角まで回すには途中で持ち替える必要がある。\n')


def acceptance(data):
    """計測結果から明示条件に外れた対象を抽出する。座席/靴の接触を区別する。"""
    issues = []
    gaps = data['static_clearance']
    def minimum(name, limit):
        if gaps[name]['mm'] < limit:
            issues.append(f"{name} {gaps[name]['mm']:.4f} mm < {limit} mm")
    for name in ('dashboard','enclosure','column'):
        minimum(name,10.)
    for name in ('helmet_intake','helmet_cage','helmet_headrest','helmet_roof'):
        minimum(name,20.)
    for name in ('足元と前デフ','足元と前足まわり','足元とノーズ'):
        minimum(name,15.)
    for hit in data['cockpit_contacts'] + data['exterior_contacts']:
        if hit['part'] in data['seat'] and 'cushion' in hit['part']:
            sink = data['seat'][hit['part']]['maximum_sink_mm']
            if sink is not None and sink <= 15.:
                continue
        issues.append(f"{hit['from']} × {hit['part']}（{hit['kind']}）")
    for name,v in data['harness'].items():
        if v['maximum_upper_mm'] > 10.:
            issues.append(f"{name} の浮き上限 {v['maximum_upper_mm']:.3f} mm")
    for name,gap in data['sole_tread_mm'].items():
        if gap > .05:
            issues.append(f"{name} の踏み面が靴底から {gap:.4f} mm")
    road = data['rim_sight']
    if (road['panel_vertical_margin_mm'] <= 0 or road['road_from_eye_m'] is None or
        road['road_from_eye_m'] > 20 or not road['crosses_windscreen'] or road['blocking_meshes']):
        issues.append(f"リム上の視線 {road}")
    view = data['eye_visibility']
    for name,v in view.items():
        if v['visible']==0 or (name in ('lower_rim','lower_spoke') and v['visible']!=v['tested']):
            issues.append(f"{name} 可視 {v['visible']}/{v['tested']}")
    for r in data['steering']['table']:
        if r['wheel']['腿・膝・腹'] < 15.:
            issues.append(f"{r['degrees']:+d}° リムと腿・膝・腹 {r['wheel']['腿・膝・腹']:.3f} mm")
        if not r['reachable']:
            continue
        for name,targets in r['arms'].items():
            for target,gap in targets.items():
                threshold = 10 if target == '腿・膝・腹' else 15
                if gap < threshold:
                    issues.append(f"{r['degrees']:+d}° {name}と{target} {gap:.3f} mm < {threshold} mm")
        if r['wheel_crossings'] or r['arm_exterior_contacts']:
            issues.append(f"{r['degrees']:+d}° 体と回転ハンドル/外装の交差")
        if r['opposite_arms_mm'] == 0.:
            issues.append(f"{r['degrees']:+d}° 左右の腕・手袋が接触または交差")
    return issues


def grip_range(data, limit):
    """提案する左右対称の持ち替え範囲に含まれる全測定サンプルの最悪値。"""
    rows = [r for r in data['steering']['fine_table'] if abs(r['degrees']) <= limit]
    assert rows and rows[0]['degrees'] == -limit and rows[-1]['degrees'] == limit
    if any(not r['reachable'] for r in rows):
        raise ValueError('到達不能な姿勢を含みます')
    def worst(fn, high=False):
        sample = (max if high else min)(rows, key=fn)
        return [sample['degrees'],fn(sample)]
    return {
        'サンプル数':len(rows),
        '腕対全外装_mm':worst(lambda r:r['arm_exterior']['mm']),
        '腕対全固定内装_mm':worst(lambda r:r['arm_cockpit']['mm']),
        '反対腕_mm':worst(lambda r:r['opposite_arms_mm']),
        '手袋対ハンドル_mm':worst(lambda r:r['wheel_gloves_mm']),
        '腕と各対象_mm':{name:worst(lambda r:r['arm_gaps_mm'][name])
                        for name in rows[0]['arm_gaps_mm']},
        'ベルト浮き上限_mm':worst(lambda r:max(r['harness_maximum_upper_mm'].values()), True),
        '交差のある舵角':[
            r['degrees'] for r in rows if r['arm_exterior_contacts'] or
            r['body_fixed_cockpit_contacts'] or r['wheel_crossings']],
    }
