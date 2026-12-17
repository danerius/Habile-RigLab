// Intentionally blocked: signed chamber volume Jacobian and mechanical topology must be confirmed before a vehicle model is claimed.
import {zeros,addOuter,gasStiffness} from './pneumatics.js';
// Generic conservative gas stiffness for explicitly supplied chamber geometry.
export function chamberMatrix(chambers,n){const K=zeros(n);for(const {gradient,pressure,volume,gamma=1.4} of chambers){if(gradient.length!==n||!(pressure>0&&volume>0&&gamma>0))throw Error('Invalid chamber');addOuter(K,gradient,gasStiffness(pressure,volume,gamma));}return K;}
