use crate::mesh::{Geometry, Instance};
use agg_gui_wgpu::{ssaa::SsaaFramebuffer, WgpuCustomRender, WgpuCustomRenderCtx};
use wgpu::{util::DeviceExt, *};

#[derive(Default)]
pub struct Renderer {
    gpu: Option<Gpu>,
    generation: u64,
    pub geometry: Option<Geometry>,
    pub instances: Vec<Instance>,
    pub uniform: [[f32; 4]; 10],
    pub dirty: bool,
}
struct Gpu {
    frame: SsaaFramebuffer,
    shadow: TextureView,
    camera: Buffer,
    passes: [(RenderPipeline, BindGroup); 2],
    vertices: Buffer,
    instances: Buffer,
}

impl Gpu {
    fn new(device: &Device, format: TextureFormat, geo: &Geometry) -> Self {
        let frame = SsaaFramebuffer::new(device, 1, 1, format, true);
        let shadow = device
            .create_texture(&TextureDescriptor {
                label: Some("Sun depth"),
                size: Extent3d {
                    width: 2048,
                    height: 2048,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: TextureDimension::D2,
                format: TextureFormat::Depth32Float,
                usage: TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            })
            .create_view(&Default::default());
        let sampler = device.create_sampler(&SamplerDescriptor {
            compare: Some(CompareFunction::LessEqual),
            mag_filter: FilterMode::Linear,
            min_filter: FilterMode::Linear,
            ..Default::default()
        });
        let camera = device.create_buffer(&BufferDescriptor {
            label: Some("Camera"),
            size: 160,
            usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let module = device.create_shader_module(include_wgsl!("studio.wgsl"));
        let vertex_attributes = vertex_attr_array![0=>Float32x3,1=>Float32x3];
        let instance_attributes =
            vertex_attr_array![2=>Float32x4,3=>Float32x4,4=>Float32x4,5=>Float32x4];
        let passes = ["shadow", "scene"].map(|name| {
            let sun = name == "shadow";
            let pipe = device.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some(name),
                layout: None,
                vertex: VertexState {
                    module: &module,
                    entry_point: Some(name),
                    compilation_options: Default::default(),
                    buffers: &[
                        VertexBufferLayout {
                            array_stride: 24,
                            step_mode: VertexStepMode::Vertex,
                            attributes: &vertex_attributes,
                        },
                        VertexBufferLayout {
                            array_stride: 64,
                            step_mode: VertexStepMode::Instance,
                            attributes: &instance_attributes,
                        },
                    ],
                },
                fragment: (!sun).then_some(FragmentState {
                    module: &module,
                    entry_point: Some("shade"),
                    compilation_options: Default::default(),
                    targets: &[Some(format.into())],
                }),
                primitive: Default::default(),
                multisample: Default::default(),
                multiview_mask: None,
                cache: None,
                depth_stencil: Some(DepthStencilState {
                    format: TextureFormat::Depth32Float,
                    depth_write_enabled: Some(true),
                    depth_compare: Some(CompareFunction::Less),
                    stencil: Default::default(),
                    bias: if sun {
                        DepthBiasState {
                            constant: 2,
                            slope_scale: 2.,
                            clamp: 0.,
                        }
                    } else {
                        Default::default()
                    },
                }),
            });
            let entries = [
                BindGroupEntry {
                    binding: 0,
                    resource: camera.as_entire_binding(),
                },
                BindGroupEntry {
                    binding: 1,
                    resource: BindingResource::TextureView(&shadow),
                },
                BindGroupEntry {
                    binding: 2,
                    resource: BindingResource::Sampler(&sampler),
                },
            ];
            let group = device.create_bind_group(&BindGroupDescriptor {
                label: Some(name),
                layout: &pipe.get_bind_group_layout(0),
                entries: if sun { &entries[..1] } else { &entries },
            });
            (pipe, group)
        });
        let (vertices, instances) = buffers(device, geo);
        Self {
            frame,
            shadow,
            camera,
            passes,
            vertices,
            instances,
        }
    }
}
fn buffers(device: &Device, geo: &Geometry) -> (Buffer, Buffer) {
    let vertices = device.create_buffer_init(&util::BufferInitDescriptor {
        label: Some("Meshes"),
        contents: bytemuck::cast_slice(&geo.vertices),
        usage: BufferUsages::VERTEX,
    });
    let instances = device.create_buffer(&BufferDescriptor {
        label: Some("Bodies"),
        size: geo.batches.last().unwrap().1.end as u64 * 64,
        usage: BufferUsages::VERTEX | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    (vertices, instances)
}
impl WgpuCustomRender for Renderer {
    fn render(&mut self, c: WgpuCustomRenderCtx<'_>) {
        let Some(geo) = &self.geometry else { return };
        if geo.batches.is_empty() {
            return;
        }
        let r = c.screen_rect;
        if r.width < 1. || r.height < 1. {
            return;
        }
        if self.generation != c.device_generation {
            self.gpu = None;
            self.generation = c.device_generation;
        }
        if let Some(gpu) = &mut self.gpu {
            if self.dirty {
                (gpu.vertices, gpu.instances) = buffers(c.device, geo);
            }
        }
        self.dirty = false;
        let g = self
            .gpu
            .get_or_insert_with(|| Gpu::new(c.device, c.surface_format, geo));
        let srgb = c.surface_format.is_srgb();
        self.uniform[9][1] = srgb as u8 as f32;
        c.queue
            .write_buffer(&g.camera, 0, bytemuck::cast_slice(&self.uniform));
        c.queue
            .write_buffer(&g.instances, 0, bytemuck::cast_slice(&self.instances));
        let scale = if r.width < 1500. && r.height < 1100. {
            2
        } else {
            1
        };
        g.frame.ensure_size(
            c.device,
            r.width.round() as u32 * scale,
            r.height.round() as u32 * scale,
        );
        let light = self.uniform[9][2] > 0.;
        let sky = |v: f64| if srgb { v.powf(2.2) } else { v };
        let colors = [Some(RenderPassColorAttachment {
            view: g.frame.render_view(),
            depth_slice: None,
            resolve_target: None,
            ops: Operations {
                load: LoadOp::Clear(wgpu::Color {
                    r: sky(if light { 0.90 } else { 0.115 }),
                    g: sky(if light { 0.93 } else { 0.156 }),
                    b: sky(if light { 0.97 } else { 0.225 }),
                    a: 1.,
                }),
                store: StoreOp::Store,
            },
        })];
        for (i, (pipeline, group)) in g.passes.iter().enumerate() {
            let sun = i == 0;
            let mut pass = c.encoder.begin_render_pass(&RenderPassDescriptor {
                color_attachments: if sun { &[] } else { &colors },
                depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                    view: if sun {
                        &g.shadow
                    } else {
                        g.frame.depth_view().unwrap()
                    },
                    depth_ops: Some(Operations {
                        load: LoadOp::Clear(1.),
                        store: if sun {
                            StoreOp::Store
                        } else {
                            StoreOp::Discard
                        },
                    }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, group, &[]);
            pass.set_vertex_buffer(0, g.vertices.slice(..));
            pass.set_vertex_buffer(1, g.instances.slice(..));
            for (mesh, instances) in &geo.batches {
                pass.draw(mesh.clone(), instances.clone());
            }
        }
        g.frame.blit_to(
            c.device,
            c.queue,
            c.encoder,
            c.target_view,
            c.target_size,
            r,
            c.parent_clip,
            c.pipelines,
        );
    }
}
