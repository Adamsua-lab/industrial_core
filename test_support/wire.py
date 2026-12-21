import struct,sys
variant=sys.argv[1]
end='>' if variant=='bswap' else '<'
num='d' if variant=='float64' else 'f'
def frame(t,c,fmt,*args):
    body=struct.pack(end+'iii'+fmt,t,c,0,*args)
    return struct.pack(end+'i',len(body))+body
j=[(i-4)*.25 for i in range(10)]
expected=(frame(10,2,'i10'+num,1234,*j)+frame(11,2,'i12'+num,7,*j,.125,2.5)
          +frame(11,2,'i12'+num,-4,*([0]*12))+frame(13,1,'7i',1,0,37,1,0,2,-1))
actual=sys.stdin.buffer.read()
assert actual==expected,(len(actual),len(expected),actual.hex(),expected.hex())
print(variant, 'PASS: four frames,',len(actual),'bytes')
