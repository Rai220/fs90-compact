extern "C" void *memset(void *p,int value,__SIZE_TYPE__ size){
  auto *dest=static_cast<unsigned char*>(p);
  for(__SIZE_TYPE__ i=0;i<size;++i)dest[i]=static_cast<unsigned char>(value);
  return p;
}
extern "C" void *memcpy(void *p,const void *q,__SIZE_TYPE__ size){
  auto *dst=static_cast<unsigned char*>(p);auto *src=static_cast<const unsigned char*>(q);
  for(__SIZE_TYPE__ i=0;i<size;++i)dst[i]=src[i];
  return p;
}
