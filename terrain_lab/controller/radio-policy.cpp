#include "include/RadioControl.h"
static terrain::RadioLease lease;
extern "C" {
void resetRadio(uint32_t seed){lease={};lease.generation=seed?seed:1;}
void invalidateRadio(){lease.invalidate();}
uint32_t radioOwner(){return lease.owner;}
uint32_t radioGeneration(){return lease.generation;}
int radioRelease(){return lease.releaseRequired;}
int radioTimeout(uint32_t now){return int(lease.timeout(now));}
int radioAccept(uint32_t generation,uint32_t client,uint32_t seq,uint32_t stamp,uint32_t action,uint32_t now,int mode){
  return int(lease.accept({generation,client,seq,stamp,terrain::RadioAction(action)},now,mode));
}
}
