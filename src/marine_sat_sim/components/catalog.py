"""Intentional offline synthetic variants, never fabricated manufacturer products."""
from .models import *


MOTOR={'R':(2.,'ohm'),'L':(.04,'H'),'Kt':(.2,'N m/A'),'Ke':(.2,'V s/rad'),
       'J_rotor':(.002,'kg m²'),'B':(.002,'N m s/rad'),'voltage_limit':(24.,'V'),
       'current_limit':(3.,'A'),'speed_limit':(30.,'rad/s')}
ENCODER={'counts_per_revolution':(65536,'counts/rev'),'noise_std_rad':(1e-5,'rad')}
IMU={'gyro_noise_std':(.0002,'rad/s'),'accelerometer_noise_std':(.002,'m/s²'),'tilt_filter_time_s':(.5,'s')}
CURRENT={'noise_std_A':(.005,'A'),'bias_A':(.001,'A'),'range_A':(20.,'A')}


def interface(category):
    if category==Category.MOTOR:
        return [ComponentInterface(kind='MECHANICAL',name='shaft',semantics='synthetic-geared-rotor-v1'),
                ComponentInterface(kind='ELECTRICAL',name='armature',semantics='DC voltage/current',minimum_voltage_V=0,maximum_voltage_V=24,required_current_A=3)]
    if category==Category.GEARBOX:return [ComponentInterface(kind='MECHANICAL',name='gear',semantics='lossless-shared-AZ-EL-v1')]
    if category in (Category.ENCODER,Category.IMU,Category.CURRENT_SENSOR):
        return [ComponentInterface(kind='MECHANICAL',name='mount',semantics='synthetic-sensor-pad-v1'),
                ComponentInterface(kind='SIGNAL',name='measurement',semantics=category.value+' sampled SI',protocol='in-process 100 Hz')]
    return [ComponentInterface(kind='MECHANICAL',name='assembly',semantics='synthetic-'+category.value+'-v1')]


def definition(category,suffix,name,values,changes=None,template=None,color='#668b9e'):
    changes=changes or {};key=f'generic.{category.value.lower().replace(" ","_")}.{suffix}'
    parameters=[ComponentParameter(key=k,value=changes.get(k,v),unit=u,effect='PHYSICS-ACTIVE',binding=f'{category.value}.{k}',
        description='Existing-model input; synthetic variation, no commercial rating') for k,(v,u) in values.items()]
    parameters += [ComponentParameter(key='sample_rate_hz',value=100.,unit='Hz',effect='METADATA-ONLY',description='Fixed existing scheduler; custom sample rates NOT YET MODELED')] if category in (Category.IMU,Category.ENCODER,Category.CURRENT_SENSOR) else []
    return ComponentDefinition(id=key,name='GENERIC / SYNTHETIC — '+name,category=category,
        description='Original synthetic fixture. '+('Intentional changes: '+str(changes) if changes else 'Baseline parameter set.'),
        physics_model={Category.MOTOR:'existing coupled DC motor',Category.GEARBOX:'existing lossless coupled gears',Category.IMU:'existing complementary IMU',
            Category.ENCODER:'existing sampled absolute encoder',Category.CURRENT_SENSOR:'existing sampled current sensor'}.get(category,'existing fixed rigid-body fixture'),
        parameter_set=ParameterSet(id=key+'.parameters',parameters=parameters),interfaces=interface(category),
        envelope_m=(.5,.5,.5),visual=VisualAsset(template=template or ('sensor' if category in (Category.IMU,Category.ENCODER,Category.CURRENT_SENSOR) else 'assembly'),color=color),
        tags=['synthetic','offline','not physically validated'])


def generic_catalog():
    ds=[]
    for suffix,name,changes,color in [('baseline','Motor baseline',{},'#688fa5'),('higher_k','Motor higher electromagnetic constant',{'Kt':.3,'Ke':.3},'#bca06c'),
                                     ('lower_inertia','Motor lower rotor inertia',{'J_rotor':.001},'#819c81')]:
        ds.append(definition(Category.MOTOR,suffix,name,MOTOR,changes,'motor',color))
    for ratio in (8.,10.,12.):ds.append(definition(Category.GEARBOX,str(int(ratio)),f'Shared gearbox {ratio:g}:1',{'ratio':(10.,'1')},{'ratio':ratio},'gearbox'))
    for count in (16384,65536,262144):ds.append(definition(Category.ENCODER,str(count),f'Encoder pair {count} counts/rev',ENCODER,{'counts_per_revolution':count},'sensor'))
    for suffix,factor in [('baseline',1.),('lower_noise',.25),('higher_noise',4.)]:
        ds.append(definition(Category.IMU,suffix,'IMU '+suffix,IMU,{'gyro_noise_std':.0002*factor,'accelerometer_noise_std':.002*factor},'sensor'))
    for suffix,noise in [('baseline',.005),('lower_noise',.001)]:ds.append(definition(Category.CURRENT_SENSOR,suffix,'Current sensor pair '+suffix,CURRENT,{'noise_std_A':noise},'sensor'))
    for category in (Category.VESSEL,Category.MOUNT,Category.ANTENNA,Category.PAYLOAD,Category.DRIVE,Category.CONTROLLER,Category.DATA_LOGGER):
        ds.append(definition(category,'baseline',category.value+' fixed fixture',{},template={Category.VESSEL:'vessel',Category.MOUNT:'mount',Category.PAYLOAD:'payload'}.get(category,'assembly')))
    return ComponentCatalog(definitions={d.id:d for d in ds})


TYPE_DEFINITION={'vessel':'generic.vessel.baseline','mount':'generic.mount.baseline','antenna':'generic.antenna.baseline',
    'az_motor':'generic.motor.baseline','el_motor':'generic.motor.baseline','gearbox':'generic.gearbox.10',
    'encoder':'generic.encoder.65536','imu':'generic.imu.baseline','current_sensor':'generic.current_sensor.baseline',
    'az_axis':'generic.antenna.baseline','el_axis':'generic.antenna.baseline','dish':'generic.payload.baseline',
    'drive':'generic.drive.baseline','pid':'generic.controller.baseline','logger':'generic.data_logger.baseline'}
PARENT_TYPE={'mount':'vessel','antenna':'mount','az_motor':'antenna','el_motor':'antenna','gearbox':'antenna','encoder':'antenna',
    'imu':'vessel','current_sensor':'antenna','az_axis':'antenna','el_axis':'az_axis','dish':'el_axis','drive':'antenna','pid':'vessel','logger':'vessel'}
# Generic visual locations are illustrative, separate from the rigid-body model.
VISUAL_POSITION={'mount':(0,0,.65),'az_motor':(-.5,-.45,.38),'el_motor':(-.1,.65,0),
    'gearbox':(-.15,0,.4),'encoder':(-.5,.42,.38),'current_sensor':(-.6,.6,.2),
    'az_axis':(0,0,.48),'el_axis':(-.1,-.45,.2),'dish':(0,0,0),'antenna':(-.5,0,.2)}


def legacy_assembly(project):
    catalog=generic_catalog();instances={};slots={};ids={c.type:c.id for c in project.graph.components}
    for c in project.graph.components:
        if c.type not in TYPE_DEFINITION:continue
        d=catalog.definitions[TYPE_DEFINITION[c.type]];parent=ids.get(PARENT_TYPE.get(c.type))
        frame='vessel_body' if c.type in ('vessel','imu','mount','pid','logger') else 'el_frame' if c.type=='dish' else 'az_frame' if c.type in ('el_motor','el_axis') else 'mount'
        position=(0,0,-5) if c.type=='mount' else VISUAL_POSITION.get(c.type,(0,0,0))
        transform=InstallationTransform(parent_frame=frame,position_m=position,effect='PHYSICS-ACTIVE' if c.type=='imu' else 'METADATA-ONLY')
        slot=MountingSlot(id=c.id+'.slot',name=c.label+' default slot',parent_instance_id=parent,transform=transform,
            allowed_categories=[d.category],required_interfaces=interface(d.category),envelope_m=(.6,.6,.6),
            bus_voltage_V=24 if d.category==Category.MOTOR else None,drive_current_A=3 if d.category==Category.MOTOR else None)
        slots[slot.id]=slot;instances[c.id]=ComponentInstance(id=c.id,definition_id=d.id,slot_id=slot.id,parent_instance_id=parent,installation=transform)
    imu_id=ids.get('imu')
    if imu_id:
        for suffix,name,position in [('deck','Vessel deck',(1.,0.,-2.)),('pedestal','Pedestal base',(0.,0.,-5.))]:
            slots['imu.'+suffix]=MountingSlot(id='imu.'+suffix,name=name,parent_instance_id=ids.get('vessel'),
                transform=InstallationTransform(parent_frame='vessel_body',position_m=position,effect='PHYSICS-ACTIVE'),
                allowed_categories=[Category.IMU],required_interfaces=interface(Category.IMU),envelope_m=(.6,.6,.6))
        slots['imu.az_future']=MountingSlot(id='imu.az_future',name='AZ frame — NOT YET MODELED',parent_instance_id=ids.get('az_axis'),
            transform=InstallationTransform(parent_frame='az_frame',effect='NOT YET MODELED'),allowed_categories=[Category.IMU],placement_support='NOT YET MODELED')
    return AssemblyConfiguration(instances=instances,definitions=catalog.definitions,slots=slots)


def assembly_for(project):return project.engineering if project.engineering is not None else legacy_assembly(project)
