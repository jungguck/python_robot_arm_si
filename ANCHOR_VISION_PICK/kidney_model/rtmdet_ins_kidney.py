# 콩팥 구멍 1클래스 (2026-12-03, 009 손목카메라 가까이보기 62장, 사람 점+SAM2)
# .6 ebp_train 환경: mim configs 의 rtmdet-ins_m 상속, COCO 사전학습에서 파인튜닝
_base_ = 'mmdet::rtmdet/rtmdet-ins_m_8xb32-300e_coco.py'

data_root = '/home/trossen/work/kidney/coco/'
classes = ("kidney",)
metainfo = dict(classes=classes, palette=[(220, 20, 220)])
load_from = '/home/trossen/work/ebp-train/rtmdet-ins_m_8xb32-300e_coco_20221123_001039-6eba602e.pth'

model = dict(
    backbone=dict(norm_cfg=dict(type='BN')),
    neck=dict(norm_cfg=dict(type='BN')),
    bbox_head=dict(num_classes=1, norm_cfg=dict(type='BN', requires_grad=True)),
    test_cfg=dict(score_thr=0.05, max_per_img=20))

max_epochs = 150
stage2_num_epochs = 20
base_lr = 0.001
interval = 10

train_dataloader = dict(
    batch_size=8, num_workers=4,
    dataset=dict(data_root=data_root, metainfo=metainfo, ann_file='train.json',
                 data_prefix=dict(img='images/'), filter_cfg=dict(filter_empty_gt=False, min_size=1)))
val_dataloader = dict(
    batch_size=4, num_workers=2,
    dataset=dict(data_root=data_root, metainfo=metainfo, ann_file='val.json', data_prefix=dict(img='images/')))
test_dataloader = val_dataloader
val_evaluator = dict(ann_file=data_root + 'val.json', metric=['bbox', 'segm'], classwise=True)
test_evaluator = val_evaluator

train_cfg = dict(max_epochs=max_epochs, val_interval=interval,
                 dynamic_intervals=[(max_epochs - stage2_num_epochs, 5)])
optim_wrapper = dict(optimizer=dict(lr=base_lr))
param_scheduler = [
    dict(type='LinearLR', start_factor=1.0e-3, by_epoch=False, begin=0, end=100),
    dict(type='CosineAnnealingLR', eta_min=base_lr * 0.05, begin=max_epochs // 2, end=max_epochs,
         T_max=max_epochs // 2, by_epoch=True, convert_to_iter_based=True),
]
custom_hooks = [
    dict(type='EMAHook', ema_type='ExpMomentumEMA', momentum=0.0002, update_buffers=True, priority=49),
    dict(type='PipelineSwitchHook', switch_epoch=max_epochs - stage2_num_epochs,
         switch_pipeline={{_base_.train_pipeline_stage2}}),
]
default_hooks = dict(checkpoint=dict(interval=interval, max_keep_ckpts=2, save_best="coco/segm_mAP", rule='greater'),
                     logger=dict(interval=5))
randomness = dict(seed=20261203)
