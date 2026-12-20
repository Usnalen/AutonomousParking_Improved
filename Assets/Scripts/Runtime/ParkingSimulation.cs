using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;

namespace AutonomousParking
{
    public sealed class ParkingSimulation : MonoBehaviour
    {
        [SerializeField] private float fixedStep=0.025f;
        [SerializeField] private bool showSensors=true,showTrail=true;
        private MapData map;private VehicleState player;private ParkingController controller;
        private readonly RangeSensors sensors=new RangeSensors();
        private readonly List<MovingObstacle> obstacles=new List<MovingObstacle>();
        private readonly List<GameObject> obstacleViews=new List<GameObject>(),views=new List<GameObject>(),wallViews=new List<GameObject>();
        private readonly List<LineRenderer> sensorLines=new List<LineRenderer>();
        private GameObject carView,stageView;private Transform[] frontWheels;
        private LineRenderer trailLine,frontTrailLine,planLine;
        private Camera cam;private Texture2D texture;private Sprite sprite;private Material lineMaterial;
        private bool paused,editMode,placing,staticMode,dragging;private int editTool=1,selectedWall=-1;
        private Vector2 clickStart,dragOffset;private float accumulator,uiScale=1,topPixels,simRate=1;
        private string mapPath="custom-map.json",notice="ЛКМ: добавить препятствие двумя кликами";
        private int lastWidth,lastHeight;private GUIStyle label,small,header,button,field;
        private void Start()
        {
            map=MapData.Open();cam=Camera.main;
            if(cam==null){var g=new GameObject("Main Camera");cam=g.AddComponent<Camera>();g.tag="MainCamera";}
            cam.orthographic=true;cam.clearFlags=CameraClearFlags.SolidColor;cam.backgroundColor=new Color32(16,25,34,255);cam.transform.rotation=Quaternion.identity;
            texture=new Texture2D(1,1);texture.SetPixel(0,0,Color.white);texture.Apply();sprite=Sprite.Create(texture,new Rect(0,0,1,1),new Vector2(0.5f,0.5f),1);
            lineMaterial=new Material(Shader.Find("Sprites/Default"));
            LayoutCamera();BuildScene();ResetSimulation();
        }
        private void LayoutCamera()
        {
            lastWidth=Screen.width;lastHeight=Screen.height;
            uiScale=Mathf.Min(Screen.width/1160f,Screen.height/650f);uiScale=Mathf.Max(0.3f,uiScale);
            topPixels=(editMode?235f:171f)*uiScale;
            float bottom=Mathf.Clamp01(1-topPixels/Screen.height);cam.rect=new Rect(0,0,1,bottom);
            float aspect=Screen.width/Mathf.Max(1f,Screen.height-topPixels);
            cam.orthographicSize=Mathf.Max(map.worldHeight/2,map.worldWidth/(2*aspect))*1.07f;
            cam.transform.position=new Vector3(map.worldWidth/2,map.worldHeight/2,-10);
        }
        private GameObject R(string name,Vector2 position,Vector2 size,Color color,int order,Transform parent=null)
        {
            var g=new GameObject(name);if(parent!=null)g.transform.SetParent(parent,false);else views.Add(g);
            var r=g.AddComponent<SpriteRenderer>();r.sprite=sprite;r.color=color;r.sortingOrder=order;
            g.transform.localPosition=new Vector3(position.x,position.y,0);g.transform.localScale=new Vector3(size.x,size.y,1);return g;
        }
        private void RectView(string name,Rect r,Color color,int order)=>R(name,r.center,r.size,color,order);
        private LineRenderer Line(string name,Color color,float width,int order)
        {
            var g=new GameObject(name);views.Add(g);var lr=g.AddComponent<LineRenderer>();lr.material=lineMaterial;lr.startColor=lr.endColor=color;lr.startWidth=lr.endWidth=width;lr.positionCount=0;lr.useWorldSpace=true;lr.sortingOrder=order;return lr;
        }
        private GameObject MakeCar(VehicleState car,Color body,bool isPlayer)
        {
            var root=new GameObject(isPlayer?"Autonomous car":"Obstacle vehicle");
            // Корень расположен на задней расчётной точке, кузов и колёса имеют собственные координаты.
            float l=car.Length,w=car.Width;float overhang=l*VehicleState.RearOverhangRatio;
            R("Shadow",new Vector2(l*0.5f-overhang,-0.05f),new Vector2(l+0.07f,w+0.08f),new Color32(12,21,29,220),10,root.transform);
            R("Body",new Vector2(l*0.5f-overhang,0),new Vector2(l,w*0.85f),body,12,root.transform);
            R("Cabin",new Vector2(l*0.52f-overhang,0),new Vector2(l*0.40f,w*0.66f),new Color32(31,52,68,255),13,root.transform);
            R("Windshield",new Vector2(l*0.72f-overhang,0),new Vector2(l*0.10f,w*0.59f),new Color32(159,216,237,255),14,root.transform);
            R("Rear window",new Vector2(l*0.34f-overhang,0),new Vector2(l*0.08f,w*0.59f),new Color32(115,170,194,255),14,root.transform);
            if(isPlayer)frontWheels=new Transform[2];
            for(int i=0;i<2;i++)
            {
                float y=(i==0?-1:1)*w*0.45f;
                R("Rear wheel",new Vector2(0,y),new Vector2(l*0.23f,w*0.19f),new Color32(14,20,25,255),11,root.transform);
                var f=R("Front wheel",new Vector2(car.WheelBase,y),new Vector2(l*0.23f,w*0.19f),new Color32(14,20,25,255),11,root.transform);
                if(isPlayer)frontWheels[i]=f.transform;
                R("Headlight",new Vector2(l*0.95f-overhang,y*0.65f),new Vector2(l*0.075f,w*0.17f),new Color32(255,235,151,255),15,root.transform);
                R("Tail light",new Vector2(l*0.035f-overhang,y*0.65f),new Vector2(l*0.06f,w*0.15f),new Color32(244,86,80,255),15,root.transform);
            }
            return root;
        }
        private void BuildScene()
        {
            foreach(var v in views)if(v!=null)Destroy(v);views.Clear();wallViews.Clear();sensorLines.Clear();
            if(carView!=null)Destroy(carView);carView=null;
            RectView("Asphalt",new Rect(0,0,map.worldWidth,map.worldHeight),new Color32(55,67,78,255),0);
            for(int x=0;x<=map.worldWidth;x+=2)R("Grid",new Vector2(x,map.worldHeight/2),new Vector2(0.022f,map.worldHeight),new Color32(79,91,101,255),1);
            for(int y=0;y<=map.worldHeight;y+=2)R("Grid",new Vector2(map.worldWidth/2,y),new Vector2(map.worldWidth,0.022f),new Color32(79,91,101,255),1);
            Rect g=map.garage.ToRect();RectView("Garage floor",g,new Color32(41,104,86,255),2);
            R("Garage center",g.center,new Vector2(g.width-0.2f,0.04f),new Color32(114,178,142,255),3);
            foreach(var w in map.GarageRects())RectView("Garage wall",w,new Color32(185,203,209,255),4);
            foreach(var w in map.walls){Rect r=w.ToRect();wallViews.Add(R("Wall",r.center,r.size,new Color32(132,148,163,255),4));}
            stageView=R("Stage",map.Stage.Rear,new Vector2(0.24f,0.24f),new Color32(255,204,86,255),5);
            trailLine=Line("Actual rear axle trace",new Color32(64,186,255,255),0.065f,5);
            frontTrailLine=Line("Actual front axle trace",new Color32(118,235,184,210),0.045f,5);
            planLine=Line("Planned path",new Color32(255,196,74,210),0.045f,4);
            for(int i=0;i<12;i++)sensorLines.Add(Line("Range sensor "+i,new Color32(115,222,239,130),0.022f,6));
            if(player!=null){carView=MakeCar(player,new Color32(42,151,239,255),true);SetCar(carView,player);}
        }
        private void ResetSimulation()
        {
            try{map.Validate();}catch(Exception e){notice=e.Message;paused=true;return;}
            ClearObstacles();var s=map.playerStart;
            player=new VehicleState(s.x,s.y,s.heading,s.length,s.width,s.minRadius,new Color32(42,151,239,255),s.maxForwardSpeed,s.maxReverseSpeed,s.sensorRange);
            controller=new ParkingController();controller.Reset(player,map);
            if(carView!=null)Destroy(carView);carView=MakeCar(player,player.Color,true);
            paused=editMode;placing=false;accumulator=0;notice="ЛКМ: выбор позиции и направления препятствия";UpdateVisuals();
        }
        private void ClearObstacles(){foreach(var o in obstacleViews)if(o!=null)Destroy(o);obstacleViews.Clear();obstacles.Clear();placing=false;}
        private void LoadMap(MapData m)
        {
            try{m.Validate();map=m;editMode=false;dragging=false;ClearObstacles();LayoutCamera();BuildScene();ResetSimulation();}
            catch(Exception e){notice="Ошибка карты: "+e.Message;}
        }
        private void Update()
        {
            if(cam==null||player==null)return;
            if(lastWidth!=Screen.width||lastHeight!=Screen.height)LayoutCamera();
            if(Input.GetKeyDown(KeyCode.Escape)){placing=false;dragging=false;notice="Действие отменено";}
            if(editMode){HandleEdit();UpdateVisuals();return;}
            HandleObstacle();
            if(!paused)
            {
                accumulator+=Mathf.Min(Time.deltaTime,0.1f)*simRate;int steps=0;
                while(accumulator>=fixedStep&&steps++<16)
                {
                    var walls=map.CollisionRects();
                    for(int i=obstacles.Count-1;i>=0;i--)
                    {
                        obstacles[i].Step(fixedStep,map,player,obstacles,walls);
                        if(!obstacles[i].IsAlive){Destroy(obstacleViews[i]);obstacleViews.RemoveAt(i);obstacles.RemoveAt(i);}
                    }
                    controller.Step(player,map,obstacles,fixedStep);accumulator-=fixedStep;
                }
                if(steps>=16)accumulator=0;
            }
            UpdateVisuals();
        }
        private Vector2 MouseWorld(){var p=cam.ScreenToWorldPoint(Input.mousePosition);return new Vector2(p.x,p.y);}
        private bool MouseOnMap()=>Input.mousePosition.y<Screen.height-topPixels && Input.mousePosition.y>=0 && Input.mousePosition.x>=0&&Input.mousePosition.x<Screen.width;
        private void HandleObstacle()
        {
            if(!MouseOnMap()||!Input.GetMouseButtonDown(0))return;
            Vector2 p=MouseWorld();if(p.x<0||p.y<0||p.x>map.worldWidth||p.y>map.worldHeight)return;
            if(staticMode){Spawn(p,Vector2.right,0);return;}
            if(!placing){clickStart=p;placing=true;notice="Второй клик — направление движения, Esc — отмена";}
            else {var d=p-clickStart;placing=false;if(d.magnitude>0.25f)Spawn(clickStart,d,1.8f);else notice="Укажите более далёкую точку";}
        }
        private void Spawn(Vector2 center,Vector2 d,float speed)
        {
            float length=speed==0?1.5f:2.2f,width=speed==0?1.5f:1.15f;Vector2 rear=center-d.normalized*length*VehicleState.CenterOffsetRatio;
            var v=new VehicleState(rear.x,rear.y,Mathf.Atan2(d.y,d.x),length,width,3.6f,new Color32(233,101,75,255));
            if(!CollisionModel.Free(v.Pose,v,map,map.CollisionRects(),obstacles,0,0.08f)||CollisionModel.Overlap(v.Pose,v.Length,v.Width,player.Pose,player.Length,player.Width,0.3f)){notice="Здесь уже занято: выберите свободное место";return;}
            var o=new MovingObstacle(v,d,speed);obstacles.Add(o);var view=speed==0?MakeBarrier(v):MakeCar(v,v.Color,false);obstacleViews.Add(view);SetCar(view,v);notice=speed==0?"Добавлено неподвижное препятствие":"Добавлен движущийся автомобиль";
        }
        private GameObject MakeBarrier(VehicleState v)
        {
            var root=new GameObject("Static barrier");float cx=v.Length*VehicleState.CenterOffsetRatio;
            R("Barrier",new Vector2(cx,0),new Vector2(v.Length,v.Width),new Color32(232,161,62,255),12,root.transform);
            for(int i=-1;i<=1;i++){var stripe=R("Stripe",new Vector2(cx+i*v.Length*0.25f,0),new Vector2(v.Length*0.12f,v.Width*0.8f),new Color32(64,54,44,255),13,root.transform);stripe.transform.localRotation=Quaternion.Euler(0,0,-30);}
            return root;
        }
        private void HandleEdit()
        {
            if(Input.GetKeyDown(KeyCode.Alpha1))editTool=1;if(Input.GetKeyDown(KeyCode.Alpha2))editTool=2;if(Input.GetKeyDown(KeyCode.Alpha3))editTool=3;if(Input.GetKeyDown(KeyCode.Alpha4))editTool=4;if(Input.GetKeyDown(KeyCode.Alpha5))editTool=5;
            Vector2 p=MouseWorld();bool inside=MouseOnMap();
            if(inside&&Input.GetMouseButtonDown(1)&&editTool==1)
            {for(int i=map.walls.Count-1;i>=0;i--)if(map.walls[i].ToRect().Contains(p)){map.walls.RemoveAt(i);BuildScene();break;}}
            if(inside&&Input.GetMouseButtonDown(0))
            {
                dragging=true;clickStart=p;selectedWall=-1;
                if(editTool==1){for(int i=map.walls.Count-1;i>=0;i--)if(map.walls[i].ToRect().Contains(p)){selectedWall=i;dragOffset=p-new Vector2(map.walls[i].x,map.walls[i].y);break;}}
                if(editTool==2)dragOffset=p-new Vector2(map.garage.x,map.garage.y);
                if(editTool==3){map.preGaragePoint=new PointData{x=Mathf.Clamp(p.x,0.5f,map.garage.x-0.8f),y=map.GarageCenterY};BuildScene();}
                if(editTool==4){map.playerStart.x=p.x;map.playerStart.y=p.y;UpdatePreview();}
            }
            if(dragging&&Input.GetMouseButton(0)&&inside)
            {
                if(editTool==1&&selectedWall>=0){var w=map.walls[selectedWall];w.x=p.x-dragOffset.x;w.y=p.y-dragOffset.y;wallViews[selectedWall].transform.position=w.ToRect().center;}
                if(editTool==2){map.garage.x=Mathf.Clamp(p.x-dragOffset.x,0.5f,map.worldWidth-map.garage.width-0.35f);map.garage.y=Mathf.Clamp(p.y-dragOffset.y,0.35f,map.worldHeight-map.garage.height-0.35f);}
                if(editTool==5){map.garage.width=Mathf.Clamp(Mathf.Abs(p.x-map.garage.x),map.playerStart.length+0.55f,map.worldWidth-map.garage.x-0.35f);map.garage.height=Mathf.Clamp(Mathf.Abs(p.y-map.garage.y),map.playerStart.width+0.55f,map.worldHeight-map.garage.y-0.35f);}
            }
            if(dragging&&Input.GetMouseButtonUp(0))
            {
                dragging=false;
                if(editTool==1&&selectedWall<0&&inside){float w=Mathf.Abs(p.x-clickStart.x),h=Mathf.Abs(p.y-clickStart.y);if(w>0.25f&&h>0.25f)map.walls.Add(new RectData{x=Mathf.Min(p.x,clickStart.x),y=Mathf.Min(p.y,clickStart.y),width=w,height=h});}
                if(editTool==1||editTool==2||editTool==5)BuildScene();
            }
        }
        private void UpdatePreview()
        {
            var s=map.playerStart;player=new VehicleState(s.x,s.y,s.heading,s.length,s.width,s.minRadius,player.Color,s.maxForwardSpeed,s.maxReverseSpeed,s.sensorRange);
            if(carView!=null)Destroy(carView);carView=MakeCar(player,player.Color,true);SetCar(carView,player);
        }
        private void SetCar(GameObject g,VehicleState c){g.transform.position=new Vector3(c.RearAxle.x,c.RearAxle.y,0);g.transform.rotation=Quaternion.Euler(0,0,c.Heading*Mathf.Rad2Deg);}
        private void SetLine(LineRenderer l,List<Vector2> points,bool visible){l.positionCount=visible?points.Count:0;for(int i=0;i<l.positionCount;i++)l.SetPosition(i,new Vector3(points[i].x,points[i].y,-0.1f));}
        private void UpdateVisuals()
        {
            if(carView==null||player==null||controller==null)return;
            SetCar(carView,player);
            if(frontWheels!=null&&frontWheels[0]!=null&&frontWheels[1]!=null)
            {
                // Внутреннее и внешнее передние колёса имеют разные углы Аккермана.
                float k=Mathf.Tan(player.Steer)/player.WheelBase;
                for(int i=0;i<2;i++){float y=(i==0?-1:1)*player.Width*0.45f;float a=Mathf.Atan2(player.WheelBase*k,1-y*k);frontWheels[i].localRotation=Quaternion.Euler(0,0,a*Mathf.Rad2Deg);}
            }
            SetLine(trailLine,controller.Trail,showTrail&&!editMode);SetLine(frontTrailLine,controller.FrontTrail,showTrail&&!editMode);SetLine(planLine,controller.Plan,showTrail&&!editMode);
            SensorReadings sr=sensors.Measure(player,map,obstacles);
            for(int i=0;i<sensorLines.Count;i++)
            {
                var l=sensorLines[i];l.positionCount=showSensors&&!editMode?2:0;if(l.positionCount==0)continue;
                float a=player.Heading+RangeSensors.Angles[i]*Mathf.Deg2Rad;Vector2 end=player.Center+new Vector2(Mathf.Cos(a),Mathf.Sin(a))*sr.Rays[i];
                l.SetPosition(0,player.Center);l.SetPosition(1,end);l.startColor=l.endColor=sr.Rays[i]<player.Length*0.8f?new Color32(255,115,91,200):new Color32(115,222,239,100);
            }
            for(int i=0;i<obstacles.Count;i++)SetCar(obstacleViews[i],obstacles[i].Vehicle);
        }
        private void InitStyles()
        {
            if(label!=null)return;
            label=new GUIStyle(GUI.skin.label){fontSize=14};label.normal.textColor=new Color32(225,234,242,255);
            small=new GUIStyle(label){fontSize=12};small.normal.textColor=new Color32(169,187,203,255);
            header=new GUIStyle(label){fontSize=22,fontStyle=FontStyle.Bold};
            button=new GUIStyle(GUI.skin.button){fontSize=13,fixedHeight=26};field=new GUIStyle(GUI.skin.textField){fontSize=13,fixedHeight=25};
        }
        private bool B(string title,float width)=>GUILayout.Button(title,button,GUILayout.Width(width));
        private void L(string s)=>GUILayout.Label(s,label);
        private string PhaseName()=>controller==null?"—":controller.Phase switch{ParkingPhase.Planning=>"ПОИСК",ParkingPhase.Approach=>"ПОДЪЕЗД",ParkingPhase.Turn=>"МАНЁВР",ParkingPhase.ReverseIn=>"ЗАДНИЙ ХОД",ParkingPhase.Waiting=>"ОЖИДАНИЕ",ParkingPhase.Blocked=>"ПУТЬ ЗАКРЫТ",ParkingPhase.Done=>"ПРИПАРКОВАН",_=>"—"};
        private void OnGUI()
        {
            if(map==null||player==null||controller==null)return;InitStyles();
            Matrix4x4 old=GUI.matrix;GUI.matrix=Matrix4x4.Scale(new Vector3(uiScale,uiScale,1));float width=Screen.width/uiScale;
            Color oldColor=GUI.color;GUI.color=new Color32(20,30,42,255);GUI.DrawTexture(new Rect(0,0,width,topPixels/uiScale),texture);GUI.color=oldColor;
            GUILayout.BeginArea(new Rect(12,6,width-24,topPixels/uiScale-8));
            GUILayout.BeginHorizontal();GUILayout.Label("Автономная парковка",header);GUILayout.FlexibleSpace();GUILayout.Label(map.name+"  •  "+PhaseName(),header);GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            if(B("Открытая карта",130))LoadMap(MapData.Open());if(B("Коридор",82))LoadMap(MapData.Corridor());if(B("Двор",62))LoadMap(MapData.Complex());
            if(B(paused?"Продолжить":"Пауза",105))paused=!paused;if(B("Сброс",68)){editMode=false;LayoutCamera();ResetSimulation();}
            if(B(showSensors?"Датчики ✓":"Датчики",88))showSensors=!showSensors;if(B(showTrail?"Путь ✓":"Путь",74))showTrail=!showTrail;
            if(B(editMode?"Готово":"Редактор",92))
            {
                if(editMode){try{map.Validate();editMode=false;LayoutCamera();BuildScene();ResetSimulation();}catch(Exception ex){notice=ex.Message;}}
                else{editMode=true;paused=true;ClearObstacles();UpdatePreview();LayoutCamera();notice="Выберите инструмент редактирования";}
            }
            GUILayout.FlexibleSpace();L("Скорость симуляции");if(B(simRate+"×",55))simRate=simRate==1?2:simRate==2?4:1;GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();if(B(staticMode?"Статич. препятствие":"Движ. препятствие",174)){staticMode=!staticMode;placing=false;notice=staticMode?"Один клик — неподвижное препятствие":"Два клика — движущееся препятствие";}
            if(B("Убрать препятствия",155))ClearObstacles();mapPath=GUILayout.TextField(mapPath,field,GUILayout.Width(146));if(B("Загрузить JSON",120))LoadJson();if(B("Сохранить JSON",120))SaveJson();GUILayout.FlexibleSpace();GUILayout.Label("Голубой/зелёный — оси  •  Жёлтый — план",small);GUILayout.EndHorizontal();
            L($"{controller.Status}   |   v = {player.Speed:F2} м/с   •   курс {player.Heading*Mathf.Rad2Deg:F1}°   •   руль {player.Steer*Mathf.Rad2Deg:F1}°   •   путь {controller.Distance:F1} м   •   поиск {controller.Expanded} узл.");
            GUILayout.Label($"Нечёткое правило: {controller.LastRule}   |   время {controller.Elapsed:F1} с   •   перепланирования {controller.Replans}   •   смены направления {controller.DirectionChanges}",small);
            GUILayout.Label(notice,small);
            if(editMode)
            {
                GUILayout.BeginHorizontal();if(B("1 Стены",90))editTool=1;if(B("2 Гараж",90))editTool=2;if(B("3 Точка",90))editTool=3;if(B("4 Старт",90))editTool=4;if(B("5 Размер",90))editTool=5;L("Инструмент: "+editTool+"  |  ЛКМ — поставить/перетащить; ПКМ — удалить стену");GUILayout.EndHorizontal();
                GUILayout.BeginHorizontal();var s=map.playerStart;float h=s.heading,r=s.minRadius,range=s.sensorRange,v=s.maxForwardSpeed,rev=s.maxReverseSpeed;
                L($"Курс {h*Mathf.Rad2Deg:F0}°");s.heading=GUILayout.HorizontalSlider(h,-Mathf.PI,Mathf.PI,GUILayout.Width(76));L($"R {r:F1} м");s.minRadius=GUILayout.HorizontalSlider(r,1,7,GUILayout.Width(63));L($"Датчик {range:F1} м");s.sensorRange=GUILayout.HorizontalSlider(range,2,12,GUILayout.Width(63));L($"V {v:F1}");s.maxForwardSpeed=GUILayout.HorizontalSlider(v,0.5f,6,GUILayout.Width(63));L($"V зад. {rev:F1}");s.maxReverseSpeed=GUILayout.HorizontalSlider(rev,0.5f,3,GUILayout.Width(63));if(B(s.initialDirection>0?"Вперёд":"Назад",75))s.initialDirection=-s.initialDirection;
                if(h!=s.heading||r!=s.minRadius||range!=s.sensorRange||v!=s.maxForwardSpeed||rev!=s.maxReverseSpeed)UpdatePreview();GUILayout.EndHorizontal();
            }
            GUILayout.EndArea();GUI.matrix=old;
        }
        private string MapFile=>Path.Combine(Application.persistentDataPath,Path.GetFileName(mapPath));
        private void SaveJson(){try{map.Validate();File.WriteAllText(MapFile,JsonUtility.ToJson(map,true));notice="Сохранено: "+MapFile;}catch(Exception e){notice=e.Message;}}
        private void LoadJson(){try{var m=JsonUtility.FromJson<MapData>(File.ReadAllText(MapFile));if(m==null)throw new Exception("Пустая карта");LoadMap(m);}catch(Exception e){notice="Ошибка загрузки: "+e.Message;}}
        private void OnDestroy(){ClearObstacles();foreach(var v in views)if(v!=null)Destroy(v);if(carView!=null)Destroy(carView);if(lineMaterial!=null)Destroy(lineMaterial);if(sprite!=null)Destroy(sprite);if(texture!=null)Destroy(texture);}
    }
}
