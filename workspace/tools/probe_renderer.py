import ctypes as c,json
X=c.CDLL('libX11.so.6');G=c.CDLL('libGL.so.1')
X.XOpenDisplay.argtypes=[c.c_char_p];X.XOpenDisplay.restype=c.c_void_p
d=X.XOpenDisplay(None);assert d
G.glXChooseFBConfig.argtypes=[c.c_void_p,c.c_int,c.POINTER(c.c_int),c.POINTER(c.c_int)];G.glXChooseFBConfig.restype=c.POINTER(c.c_void_p)
attrs=(c.c_int*15)(0x8012,1,0x8010,4,0x8011,1,8,8,9,8,10,8,12,24,0)
count=c.c_int();cfg=G.glXChooseFBConfig(d,0,attrs,c.byref(count))
print(json.dumps({'matching_GLX_configs':count.value}),flush=True)
assert count.value>0
G.glXCreateNewContext.argtypes=[c.c_void_p,c.c_void_p,c.c_int,c.c_void_p,c.c_int];G.glXCreateNewContext.restype=c.c_void_p
ctx=G.glXCreateNewContext(d,cfg[0],0x8014,None,1)
print(json.dumps({'GLX_context_created':bool(ctx)}),flush=True)
assert ctx
G.glXCreatePbuffer.argtypes=[c.c_void_p,c.c_void_p,c.POINTER(c.c_int)];G.glXCreatePbuffer.restype=c.c_ulong
pbuf=G.glXCreatePbuffer(d,cfg[0],(c.c_int*5)(0x8041,1,0x8040,1,0))
G.glXMakeContextCurrent.argtypes=[c.c_void_p,c.c_ulong,c.c_ulong,c.c_void_p]
assert G.glXMakeContextCurrent(d,pbuf,pbuf,ctx)
G.glGetString.argtypes=[c.c_uint];G.glGetString.restype=c.c_char_p
print(json.dumps({'renderer':G.glGetString(0x1F01).decode(),'vendor':G.glGetString(0x1F00).decode(),'version':G.glGetString(0x1F02).decode()}),flush=True)
