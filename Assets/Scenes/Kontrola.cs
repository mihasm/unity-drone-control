using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class Kontrola : MonoBehaviour
{

    public float thrust = 1.0f;
    public Rigidbody rb;
    public Vector3 direction;

    public float v_x;
	public float s_x=0;
	public float s_x_last=0;

	public float v_y;
	public float s_y=0;
	public float s_y_last=0;

	public float v_z;
	public float s_z=0;
	public float s_z_last=0;

	private float error_prior;
	private float integral_prior;
	private float error;
	private float desired_value;
	private float actual_value;
	private float integral;
	private float derivative;
	private float output;
	private float bias=0.0f;
	public float Kp;
	public float Ki;
	public float Kd;

    private double cur_time;
    private double last_time;
    private float dt;


	public Vector3 last;

    void Start()
    {
        rb = GetComponent<Rigidbody>();
        //Debug.Log("I am alive!");
        last = transform.position;
        cur_time = Time.realtimeSinceStartup;
        last_time=cur_time;

        desired_value=0; //velocity zero
    }

    void FixedUpdate()
    {

    	// get velocities
		s_x = transform.position.x-last.x;
		v_x = s_x / Time.deltaTime;
		s_x_last = s_x;

		s_y = transform.position.y-last.y;
		v_y = s_y / Time.deltaTime;
		s_y_last = s_y;

		s_z = transform.position.z-last.z;
		v_z = s_z / Time.deltaTime;
		s_z_last = s_z;

		last = transform.position;

		cur_time=Time.realtimeSinceStartup;
		dt=(float)cur_time-(float)last_time;
		//Debug.Log("dt"+dt);
		last_time=cur_time;

		actual_value=v_y;
		error=desired_value-actual_value;
		integral=integral_prior+error*dt;
		derivative=(error-error_prior)/dt;
		output=Kp*error+Ki*integral+Kd*derivative+bias;
		error_prior=error;
		integral_prior=integral;

		// rb.AddForce(transform.forward * thrust);
    	rb.AddForceAtPosition(transform.up.normalized*output, transform.position);

		//Debug.Log(a_y);
		//Debug.Log("Output = " +output);

    }
}

