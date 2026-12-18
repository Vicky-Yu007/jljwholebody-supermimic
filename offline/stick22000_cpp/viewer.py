import time
import viser
from acceptance import m, mj, np, trial

class Viewer:
    def __init__(self):
        self.axis = False
        self.restart = False
        self.server = server = viser.ViserServer(host="127.0.0.1",port=18091)
        server.scene.add_grid("/floor",width=50,height=12,cell_size=.25)
        server.initial_camera.position=(2.6,-2.7,1.45)
        server.initial_camera.look_at=(.3,0,.8)
        server.gui.add_markdown("**22000 步 · C++ / ONNX**  \n等待 ready 后推杆，松杆停稳后等 ready_stopped 再推。")
        self.status=server.gui.add_markdown("等待连接")
        @server.gui.add_button("推杆").on_click
        def push(_): self.axis=True
        @server.gui.add_button("松杆").on_click
        def release(_): self.axis=False
        @server.gui.add_button("重置仿真").on_click
        def reset(_): self.restart=True
        self.nodes={}
        for i in np.where(m.geom_group==1)[0]:
            j=m.geom_dataid[i]
            v,f=m.mesh_vertadr[j],m.mesh_faceadr[j]
            self.nodes[i]=server.scene.add_mesh_simple(f"/robot/g{i}",
                vertices=m.mesh_vert[v:v+m.mesh_vertnum[j]].copy(),
                faces=m.mesh_face[f:f+m.mesh_facenum[j]].copy(),color=(184,203,222))
    def draw(self,d,t,phase):
        if not self.server.get_clients():self.restart=True
        if self.restart:return True
        if t%2==0:
            with self.server.atomic():
                quat=np.empty(4)
                for i,node in self.nodes.items():
                    mj.mju_mat2Quat(quat,d.geom_xmat[i])
                    node.wxyz=tuple(quat)
                    node.position=tuple(d.geom_xpos[i])
                if t%10==0:
                    self.status.content=f"**{phase}** · {t/50:.1f} s · 前进 {d.qpos[0]:.2f} m · {'推杆' if self.axis else '松杆'}"
        time.sleep(max(0,self.start+t*.02-time.monotonic()))
        return False
    def run(self):
        while True:
            self.axis=self.restart=False
            while not self.server.get_clients():time.sleep(.1)
            self.start=time.monotonic()
            trial(('fixed',1.25,2.5,0,0,0),self)
            if not self.restart:
                self.status.content="仿真提前结束，请重置"
                while not self.restart:time.sleep(.1)

Viewer().run()
