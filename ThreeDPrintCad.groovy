import com.neuronrobotics.bowlerstudio.creature.ICadGenerator
import com.neuronrobotics.bowlerstudio.creature.MobileBaseCadManager
import com.neuronrobotics.bowlerstudio.physics.TransformFactory
import com.neuronrobotics.bowlerstudio.vitamins.Vitamins
import com.neuronrobotics.sdk.addons.kinematics.DHParameterKinematics
import com.neuronrobotics.sdk.addons.kinematics.MobileBase
import com.neuronrobotics.sdk.addons.kinematics.math.TransformNR

import eu.mihosoft.vrl.v3d.CSG
import eu.mihosoft.vrl.v3d.Cube
import javafx.scene.transform.Affine


class myCadGen implements ICadGenerator{
	eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance csgdb;
	public myCadGen(eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance db) {
		csgdb=db;
	}
	private ArrayList<CSG> placedVitamins(def vitamins, Affine manipulator, TransformNR offset = new TransformNR()) {
		// Bake current poses; the manager caches CAD with placement already applied
		return vitamins.collect { vitamin ->
			CSG origin = MobileBaseCadManager.vitaminMakeCSG(csgdb, vitamin)
			CSG placed = origin.transformed(TransformFactory.nrToCSG(vitamin.getLocation()))
				.transformed(TransformFactory.nrToCSG(offset))
			placed.setIsWireFrame(true)
			placed.syncProperties(csgdb, origin)
			placed.setManipulator(manipulator)
			return placed
		}
	}
	@Override
	public ArrayList<CSG> generateCad(DHParameterKinematics d, int i) {
		def conf = d.getLinkConfiguration(i)
		def servo = Vitamins.getConfiguration(conf.getElectroMechanicalType(), conf.getElectroMechanicalSize())
		double halfHeight = servo.servoShaftSideHeight / 2
		conf.getElectroMechanicalVitamin().getLocation().setZ(
			halfHeight - servo.bottomOfFlangeToTopOfBody + servo.flangeThickness)
		conf.getShaftVitamin().getLocation().setZ(halfHeight)
		MobileBaseCadManager manager  = MobileBaseCadManager.get(csgdb,d.getLinkConfiguration(i));
		TransformNR offset = d.getDHStep(i).inverse();
		
		ArrayList<CSG> back =[]
		back.add(new Cube(1).toCSG())
		for(CSG c:back)
			c.setManipulator(d.getLinkObjectManipulator(i))
		Affine lastLinkAffine = i==0? d.getRootListener() :d.getListener(i-1);
		Affine manipulator = d.getListener(i);
		
		if(manager!=null) {
			back.addAll(manager.getOriginVitaminsDisplay(csgdb,
				d.getAbstractLink(i),
				manipulator,offset));
			back.addAll(manager.getDefaultVitaminsDisplay(csgdb,
				d.getAbstractLink(i),
				manipulator));
			back.addAll(manager.getPreviousLinkVitaminsDisplay(csgdb,
				d.getAbstractLink(i),
				lastLinkAffine));
		}else{
			println "No manager found for "+d.getScriptingName()+" "+i
		}
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		if(manager!=null) {
			back.addAll(placedVitamins(d.getAbstractLink(i).getOriginVitamins(),
				manipulator,offset));
			back.addAll(placedVitamins(d.getAbstractLink(i).getDefaultVitamins(),
				manipulator));
			back.addAll(placedVitamins(d.getAbstractLink(i).getPreviousLinkVitamins(),
				lastLinkAffine));
		}
		for(CSG c:back) {
			if( c!=null) {
				c.setManufacturing({return null})
				c.setIsHole(true);
			}
		}
		return back;
	}

	@Override
	public ArrayList<CSG> generateBody(MobileBase b) {
		MobileBaseCadManager manager  = MobileBaseCadManager.get(csgdb,b);
		ArrayList<CSG> back =[]
		back.addAll(manager.getVitaminsDisplay(csgdb,b,b.getRootListener()));
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		back.addAll(placedVitamins(b.getVitamins(),b.getRootListener()));
		for(CSG c:back) {
			c.setManufacturing({return null})
		}
		for(DHParameterKinematics kin:b.getAllDHChains()) {
			CSG limbRoot =new Cube(1).toCSG()
			limbRoot.setManipulator(kin.getRootListener())
			back.add(limbRoot)

		}
		return back;
	}
	
	
}

return new myCadGen(csgdb)


