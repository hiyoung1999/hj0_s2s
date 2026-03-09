# 文件格式说明


## meshes
原stl文件

## meshes_s
将面简化后的stl文件

### usd
用于isaaclab训练的模型文件



## usd 转换方法

！！！ 转换时需注意
```
  <!-- 在使用urdf转xml文件时需要解开下面的注释 -->
  <!-- 在使用urdf转usd文件时需要关闭下面注释 -->
  <link name="world"></link>  

	<joint name="floating_base_joint" type="floating">
		<parent link="world" />
		<child link="base_link" />
	</joint>
```

```
cd IsaacLab
# run the converter
./isaaclab.sh -p scripts/tools/convert_urdf.py \
  /home/ehr/Desktop/论文/urdf/hj0_description/urdf/hj0.urdf \
  /home/ehr/Desktop/论文/urdf/hj0_description/usd/hj0.usd \
  --joint-stiffness 0.0 \
  --joint-damping 0.0 \
  --joint-target-type none
```