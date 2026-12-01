// Vertical component of all terrain forces acting on the selected sole (world +Z).
export function verticalReaction(mj,model,data,pad,buffer,platform=null){
 let z=0;
 const contacts=data.contact;
 try{
  for(let i=0;i<contacts.size();i++){
   const c=contacts.get(i);
   try{
    if(c.efc_address<0||(c.geom1!==pad&&c.geom2!==pad))continue;
    const onSecond=c.geom2===pad,other=onSecond?c.geom1:c.geom2;
    if(platform===null?!(model.geom_contype[other]&5):other!==platform)continue;
    const f=buffer.GetView();mj.mj_contactForce(model,data,i,f);
    const basis=c.frame;
    z+=(onSecond?1:-1)*(basis[2]*f[0]+basis[5]*f[1]+basis[8]*f[2]);
   }finally{c.delete();}
  }
 }finally{contacts.delete();}
 return z;
}
