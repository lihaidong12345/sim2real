import * as THREE from 'three'

/**
 * 票95 刀1:合成缺陷贴花图层——meta.defects 实例(pos/normal/size/seed)→ 后端同口径
 * PNG(gen_texture 单源,与 YOLO 训练渲染同观感)→ 平面贴花挂实景。
 *  - 「真实缺陷长相」图层,与检出红球标注(defectHits)共存:贴花=墙上的缺陷本体,红球=检出位置;
 *  - ENU → scene 系 (E,U,−N) 纯换轴(与 enuToScene 同式),不依赖模型装载矩阵(实例坐标即平台 ENU);
 *  - 沿法线抬 2cm + polygonOffset 防 z-fighting;alphaTest 0.02 免排序毛边;
 *  - 按需加载:开关首次打开才拉实例清单+纹理(kannonzaki 3 张 ~1.6MB),不影响首帧。
 */

export interface DefectDecalLayer {
  /** 幂等显示:首次调用拉实例清单与全部贴花纹理,之后仅切可见。返回实例数(0=场景无缺陷实例)。 */
  show(): Promise<number>
  hide(): void
  dispose(): void
}

const NORMAL_LIFT_M = 0.02

export function createDefectDecalLayer(scene: THREE.Scene, sceneId: string): DefectDecalLayer {
  const group = new THREE.Group()
  group.name = 'defectDecalLayer'
  group.visible = false
  scene.add(group)

  const loader = new THREE.TextureLoader()
  const disposables: Array<{ dispose(): void }> = []

  async function show(): Promise<number> {
    const res = await fetch(`/api/defects/scenes/${encodeURIComponent(sceneId)}/instances`)
    if (!res.ok) return 0
    const body = (await res.json()) as {
      instances: Array<{ id: string; type: string; pos: number[]; normal: number[]; size: number[] }>
    }
    const instances = body.instances ?? []
    if (!instances.length) return 0
    const q = new THREE.Quaternion()
    const toScene = (p: number[]) => new THREE.Vector3(p[0], p[2], -p[1])
    await Promise.all(
      instances.map(
        (inst) =>
          new Promise<void>((resolve) => {
            const url = `/api/defects/scenes/${encodeURIComponent(sceneId)}/decals/${encodeURIComponent(inst.id)}.png`
            loader.load(
              url,
              (tex) => {
                tex.colorSpace = THREE.SRGBColorSpace
                const mat = new THREE.MeshBasicMaterial({
                  map: tex,
                  transparent: true,
                  alphaTest: 0.02,
                  depthWrite: false,
                  side: THREE.DoubleSide,
                  polygonOffset: true,
                  polygonOffsetFactor: -2,
                  polygonOffsetUnits: -2,
                })
                const mesh = new THREE.Mesh(new THREE.PlaneGeometry(inst.size[0], inst.size[1]), mat)
                mesh.position.copy(toScene(inst.pos)).addScaledVector(toScene(inst.normal), NORMAL_LIFT_M)
                q.setFromUnitVectors(new THREE.Vector3(0, 0, 1), toScene(inst.normal).normalize())
                mesh.quaternion.copy(q)
                mesh.renderOrder = 2
                mesh.name = `defectDecal-${inst.id}`
                group.add(mesh)
                disposables.push(tex, mat, mesh.geometry)
                resolve()
              },
              undefined,
              () => resolve(), // 单张纹理失败不拖垮整层
            )
          }),
      ),
    )
    group.visible = true
    return instances.length
  }

  function hide(): void {
    group.visible = false
  }

  function dispose(): void {
    for (const d of disposables) d.dispose()
    disposables.length = 0
    group.removeFromParent()
  }

  return { show, hide, dispose }
}
